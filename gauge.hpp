// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "store.hpp"

// Block metrology on measured samples only. The requested reference sizes
// are never passed into the fit. Calibration and exported vertices are not
// modified. The support surrounding the object is not a scanned underside.
namespace gauge {
constexpr double pitch=1.2;

inline double quantile(vector<double>& x,double pct){
    if(x.empty())throw runtime_error("Empty measurement region");
    double rank=(x.size()-1)*pct;
    auto at=x.begin()+size_t(rank);
    nth_element(x.begin(),at,x.end());
    double f=rank-floor(rank);
    return f>0?*at+f*(*min_element(at+1,x.end())-*at):*at;
}

struct PlaneInfo {
    int count=0,sites=0;
    double rms=0,coverage=0;
};
struct Dimension {
    string kind;
    double mm;
    vector<PlaneInfo> faces;
    int axis=2,gridCount=0;
    double first=0,low=0,high=0;
    double pointFit=NAN;
    double minArea()const{
        double val=100;
        for(auto& f:faces)val=min(val,f.coverage);
        return val;
    }
};
struct Support {
    bool usable=false;
    int candidates=0,sites=0,sectors=0;
    double z=NAN,tilt=0,residual=0;
    string reason="Too few patches outside the part and marker discs.";
};
struct Result {
    bool mesh=false,undersideObserved=false;
    bool pointCheck=false,disagrees=false;
    int region=0,cropped=0;
    double markerP95=0,top=NAN;
    Support support;
    V extents{},angles{};
    vector<Dimension> sizes;
    vector<string> warnings;
    // Compare independently fitted surfaces only after both checks have
    // established the layout. Height is paired by datum. The side lengths
    // are matched by order, independent of plate axes and reference values.
    void comparePoints(const Result& raw){
        if(!mesh||raw.mesh)return;
        pointCheck=true;
        if(sizes.size()!=3||raw.sizes.size()!=3){
            warnings.push_back("Cannot compare mesh and point dimensions without both complete fits.");
            return;
        }
        auto height=[](auto& a){return a.axis==2;};
        auto a=find_if(sizes.begin(),sizes.end(),height);
        auto b=find_if(raw.sizes.begin(),raw.sizes.end(),height);
        if(a==sizes.end()||b==raw.sizes.end()||a->kind!=b->kind){
            warnings.push_back("Point and mesh fits use different base references. Comparison withheld.");
            return;
        }
        size_t next=0;
        for(auto& d:sizes){
            if(d.axis==2)d.pointFit=b->mm;
            else{
                if(raw.sizes[next].axis==2)next++;
                d.pointFit=raw.sizes[next++].mm;
            }
            if(abs(d.mm-d.pointFit)>.05)disagrees=true;
        }
        if(disagrees)
            warnings.insert(warnings.begin(),"Mesh and registered points differ by over 0.05 mm. Inspect sparse faces and edges.");
    }
    string json(array<double,3> reference)const{
        sort(reference.begin(),reference.end());
        ostringstream o;
        o<<fixed<<setprecision(3)<<"{\"ok\":true,\"method\":\"faces\",\"geometry\":\""
         <<(mesh?"mesh":"registered scan")<<"\",\"underside_observed\":"<<(undersideObserved?"true":"false")
         <<",\"patch_mm\":"<<pitch
         <<",\"grid_trials\":9,\"points_in_region\":"<<region<<",\"points_in_footprint\":"<<cropped
         <<",\"marker_plane_p95_mm\":"<<markerP95;
        if(pointCheck)o<<",\"point_check\":"<<quoted(sizes.empty()||!isfinite(sizes.front().pointFit)?
                       "incomplete":disagrees?"difference_over_0.05_mm":"within_0.05_mm");
        if(extents[0]>0)o<<",\"trimmed_extents_mm\":["<<extents[0]<<","<<extents[1]<<"]";
        if(isfinite(top))o<<",\"top_to_markers_mm\":"<<top;
        o<<",\"orientation_adjustment_deg\":["<<angles[0]<<","<<angles[1]<<","<<angles[2]<<"]";
        auto& v=support;
        o<<",\"support_plane\":{\"usable\":"<<(v.usable?"true":"false")
         <<",\"source\":\"registered scan\",\"candidate_patches\":"<<v.candidates
         <<",\"excluded_marker_radius_mm\":5.5";
        if(isfinite(v.z))o<<",\"center_z_mm\":"<<setprecision(4)<<v.z<<setprecision(3)
           <<",\"tilt_deg\":"<<v.tilt<<",\"median_residual_mm\":"<<v.residual
           <<",\"inlier_patches\":"<<v.sites<<",\"sectors_of_8\":"<<v.sectors;
        if(!v.usable)o<<",\"reason\":"<<quoted(v.reason);
        o<<"},\"dimensions\":[";
        for(size_t i=0;i<sizes.size();i++){
            auto& d=sizes[i];double mm=round(d.mm*1000.)*.001;
            o<<(i?",":"")<<"{\"kind\":"<<quoted(d.kind)<<",\"mm\":"<<mm;
            o<<",\"grid_fits\":"<<d.gridCount<<",\"first_grid_mm\":"<<d.first
             <<",\"grid_min_mm\":"<<d.low<<",\"grid_max_mm\":"<<d.high<<",\"grid_range_mm\":"<<d.high-d.low;
            if(isfinite(d.pointFit))
                o<<",\"registered_points_mm\":"<<d.pointFit<<",\"mesh_minus_points_mm\":"<<d.mm-d.pointFit;
            auto field=[&](const char* name,auto read){
                o<<","<<quoted(name)<<":[";
                for(size_t j=0;j<d.faces.size();j++)o<<(j?",":"")<<read(d.faces[j]);
                o<<"]";
            };
            field("support",[](auto& f){return f.count;});
            field("patches",[](auto& f){return f.sites;});
            field("observed_grid_pct",[](auto& f){return f.coverage;});
            field("rms_mm",[](auto& f){return f.rms;});
            if(sizes.size()==3)o<<",\"reference_mm\":"<<setprecision(6)<<reference[i]<<setprecision(3)
                                <<",\"difference_mm\":"<<mm-reference[i];
            o<<"}";
        }
        o<<"],\"warnings\":[";
        for(size_t i=0;i<warnings.size();i++)o<<(i?",":"")<<quoted(warnings[i]);
        o<<"]}";return o.str();
    }
};

struct Sample {
    int key;
    float u,v,z;
};
struct Patch {
    double u,v,z;
    int count;
};
struct Tiles {
    vector<Sample> data;
    void add(double u,double v,double z,int phase){
        // A 500 mm maximum diameter keeps these indices well separated.
        int key=1024*int(floor(u/pitch+(phase/3)/3.))+int(floor(v/pitch+(phase%3)/3.));
        data.push_back({key,float(u),float(v),float(z)});
    }
    vector<Patch> reduce(){
        sort(data.begin(),data.end(),[](auto& p,auto& q){
            return p.key==q.key?p.z<q.z:p.key<q.key;
        });
        vector<Patch> result;
        for(size_t i=0,end;i<data.size();i=end){
            end=i+1;
            while(end<data.size()&&data[end].key==data[i].key)end++;
            size_t n=end-i;if(n<3)continue;
            auto at=[&](double fraction){
                double rank=(n-1)*fraction;
                size_t j=i+size_t(rank);
                return data[j].z+(rank-floor(rank))*(data[j+1].z-data[j].z);
            };
            if(at(.75)-at(.25)>=.35)continue;
            double u=0,v=0;
            for(size_t k=i;k<end;k++){u+=data[k].u;v+=data[k].v;}
            result.push_back({u/n,v/n,at(.5),int(n)});
        }
        return result;
    }
};

// Bounded influence on the residual. Start wide enough to correct a
// slightly rotated silhouette and narrow to the flat portion of the face.
using Coef=cv::Vec<double,8>;
struct Equation {Coef a;double z;};
inline bool solve(const vector<Equation>& eq,Coef& coeff,double width=.16){
    if(eq.empty())return false;
    for(int iter=0;iter<14;iter++){
        cv::Matx<double,8,8> normal=cv::Matx<double,8,8>::zeros();
        Coef rhs{},delta{};
        double scale=max(width,.5*pow(.75,iter));
        for(auto& row:eq){
            double dz=row.z-row.a.dot(coeff),ratio=dz/scale;
            double w=1./((1+ratio*ratio)*(1+ratio*ratio));
            for(int i=0;i<8;i++)if(row.a[i]!=0){
                double x=w*row.a[i];
                rhs[i]+=x*dz;
                for(int j=0;j<=i;j++)normal(i,j)+=x*row.a[j];
            }
        }
        for(int i=0;i<8;i++){
            if(!normal(i,i))normal(i,i)=1.;
            for(int j=0;j<i;j++)normal(j,i)=normal(i,j);
        }
        if(!cv::solve(normal,rhs,delta,cv::DECOMP_CHOLESKY))return false;
        coeff+=delta;
        if(iter>=6&&delta.dot(delta)<1e-12)break;
    }
    return isfinite(coeff.dot(coeff));
}
inline bool plane(const vector<Patch>& sites,V& fit,double width=.16){
    vector<double> depths;vector<Equation> eq;
    for(auto p:sites){
        Coef row{};row[0]=p.u;row[1]=p.v;row[2]=1;
        eq.push_back({row,p.z});depths.push_back(p.z);
    }
    Coef coeff{};coeff[2]=quantile(depths,.5);
    if(!solve(eq,coeff,width))return false;
    fit={coeff[0],coeff[1],coeff[2]};
    return true;
}

struct Bounds {
    V center{},half{};
    double c=1,s=0;
    V rotate(V p)const{return {c*p[0]+s*p[1],-s*p[0]+c*p[1],p[2]};}
    bool fit(Cloud& a,double radius,Result& report){
        report.region=int(a.size());
        auto fail=[&](string text){report.warnings.push_back(text);return false;};
        if(a.size()<1500)return fail("Too few samples above the marker plate.");
        int n=int(2*radius/1.5)+2;
        cv::Mat density=cv::Mat::zeros(n,n,CV_32S),labels;
        auto bin=[&](P p){return cv::Point(int((p[1]+radius)/1.5),int((p[0]+radius)/1.5));};
        for(auto p:a)density.at<int>(bin(p))++;
        int count=cv::connectedComponents(density>=clamp(int(a.size()/35000),3,16),labels);
        if(count<2)return fail("No connected footprint.");
        vector<int> votes(count);
        for(auto p:a)votes[labels.at<int>(bin(p))]++;
        int main=int(max_element(votes.begin()+1,votes.end())-votes.begin());
        cv::Mat mask;cv::dilate(labels==main,mask,cv::Mat());
        a.erase(remove_if(a.begin(),a.end(),[&](P p){return !mask.at<uchar>(bin(p));}),a.end());
        report.cropped=int(a.size());
        if(a.size()<1500)return fail("Insufficient connected support.");
        vector<double> values;values.reserve(a.size());
        for(auto p:a)values.push_back(p[2]);
        double limit=quantile(values,.95)+1.5;
        a.erase(remove_if(a.begin(),a.end(),[&](P p){return p[2]>=limit;}),a.end());
        if(a.size()<1500)return fail("Unstable upper surface.");
        size_t stride=max<size_t>(1,a.size()/24000);
        auto bounds=[&](int axis,size_t step){
            values.clear();
            for(size_t i=0;i<a.size();i+=step)values.push_back(rotate(V(a[i]))[axis]);
            double lo=quantile(values,.005),hi=quantile(values,.995);
            return pair<double,double>{lo,hi};
        };
        double best=1e12,angle=0;
        for(int k=0;k<360;k++){
            double theta=k*(CV_PI/720.);
            c=cos(theta);s=sin(theta);
            auto [x0,x1]=bounds(0,stride);auto [y0,y1]=bounds(1,stride);
            double area=(x1-x0)*(y1-y0);
            if(area<best){best=area;angle=theta;}
        }
        c=cos(angle);s=sin(angle);
        for(int j=0;j<2;j++){
            auto [lo,hi]=bounds(j,1);
            center[j]=(lo+hi)*.5;half[j]=(hi-lo)*.5;
        }
        values.clear();for(auto p:a)values.push_back(p[2]);
        center[2]=half[2]=.5*quantile(values,.96);report.extents=2.*half;
        if(min({half[0],half[1],half[2]})<4)return fail("Block dimensions must be at least 8 mm.");
        for(auto& p:a)p=P(rotate(V(p))-center);
        return true;
    }
};

inline Support fitSupport(const Cloud& floor,const Points& dots,const Bounds& b,double radius,int phase){
    Support info;
    int side=int(ceil(4*radius));
    cv::Mat clear(2*side+1,2*side+1,CV_8U,cv::Scalar(1));
    auto bin=[&](V p){return cv::Point(cvRound(4*p[0])+side,cvRound(4*p[1])+side);};
    for(auto p:dots)cv::circle(clear,bin(p),22,0,-1);
    Tiles data;
    for(auto p:floor){
        if(!clear.at<uchar>(bin(V(p))))continue;
        V x=b.rotate(V(p))-b.center;
        double e=max(0.,abs(x[0])-b.half[0]),f=max(0.,abs(x[1])-b.half[1]);
        if(e*e+f*f>4&&e*e+f*f<24*24)data.add(x[0],x[1],p[2],phase);
    }
    auto sites=data.reduce();
    info.candidates=int(sites.size());
    if(sites.size()<60)return info;
    V coeff;
    if(!plane(sites,coeff,.17)){info.reason="Insufficient spread of support points.";return info;}
    int seen[8]={};
    vector<double> absError;
    for(auto& p:sites){
        double e=abs(p.z-V(p.u,p.v,1.).dot(coeff));
        absError.push_back(e);
        if(e>=.25)continue;
        seen[int((atan2(p.v,p.u)+CV_PI)*(4/CV_PI))%8]++;
        info.sites++;
    }
    for(int n:seen)info.sectors+=n>=6;
    info.residual=quantile(absError,.5);
    info.z=coeff[2];double slope=hypot(coeff[0],coeff[1]);
    info.tilt=atan(slope)*180/CV_PI;
    info.usable=info.sites>=65&&info.sites>=.65*sites.size()&&info.sectors>=6&&
                info.residual<=.15&&slope<=.025&&abs(info.z)<=1.1;
    info.reason=info.usable?"":"The surrounding surface is sparse, uneven or tilted.";
    return info;
}

struct Wall {
    int axis=0,u=0,v=0;
    bool found=false,accepted=false;
    double area=0,offset=0,normalLength=1;
    V estimate{},slopes{};
    vector<Patch> points;
    PlaneInfo summary;

    void collect(const Cloud& cloud,V half,int j,int sign,int phase){
        axis=j;u=j==0?1:0;v=j==2?1:2;
        double a=half[u]-1.5,b=half[v]-1.5;
        area=4*a*b;
        Tiles samples;size_t background=0;
        for(auto p:cloud){
            if(abs(p[u])>=a||abs(p[v])>=b)continue;
            double d=half[j]-sign*p[j];
            if(abs(d)<1.35)samples.add(p[u],p[v],p[j],phase);
            else if(d>1.7&&d<3.4)background++;
        }
        if(samples.data.size()<max(80.,1.5*background))return;
        points=samples.reduce();
        if(points.size()<18||!plane(points,estimate)||hypot(estimate[0],estimate[1])>.065)return;
        int count=0;double x=0,y=0,xx=0,xy=0,yy=0;
        for(auto& p:points)if(abs(p.z-V(p.u,p.v,1.).dot(estimate))<.25){
            x+=p.u;y+=p.v;xx+=p.u*p.u;xy+=p.u*p.v;yy+=p.v*p.v;count++;
        }
        if(count<15)return;
        xx=(xx-x*x/count)/(count-1);yy=(yy-y*y/count)/(count-1);xy=(xy-x*y/count)/(count-1);
        double minor=.5*(xx+yy-hypot(xx-yy,2*xy));
        double width=min(half[u],half[v]);
        found=minor>=min(3.,.05*width*width);
    }
    V position(const Patch& p)const{V q{};q[u]=p.u;q[v]=p.v;return q;}
    void assess(double value,V rotation){
        if(abs(value-estimate[2])>.3)return;
        offset=value;
        V unit{};unit[axis]=1;
        slopes=unit.cross(rotation);
        normalLength=sqrt(1+slopes.dot(slopes));
        double ss=0;
        for(auto& p:points){
            double error=(p.z-value-slopes.dot(position(p)))/normalLength;
            if(abs(error)>=.25)continue;
            ss+=error*error;summary.sites++;summary.count+=p.count;
        }
        if(summary.sites<15)return;
        summary.rms=sqrt(ss/summary.sites);
        summary.coverage=min(100.,round(1000.*pitch*pitch*summary.sites/area)/10.);
        accepted=true;
    }
};

// A point at plate height can also belong to the table. Only a second
// pass, cropped before alignment and seen from below in the base frame,
// may supply an underside. Fit an independent normal before enforcing
// parallel faces, and require spread over the footprint.
inline bool lowerFace(const Cloud& data,const Bounds& b,const Wall& top,V rotation,Wall& bottom,int phase){
    if(data.size()<250)return false;
    bottom.collect(data,b.half,2,-1,phase);
    if(!bottom.found)return false;
    V difference=bottom.estimate-top.estimate;
    if(hypot(difference[0],difference[1])>.018)return false;
    vector<double> z;
    for(auto& p:bottom.points)z.push_back(p.z-top.slopes.dot(bottom.position(p)));
    double height=quantile(z,.5);
    for(int k=0;k<10;k++){
        double sum=0,total=0;
        for(auto a:z){
            double r=(a-height)/.16,w=1./((1+r*r)*(1+r*r));
            sum+=w*a;total+=w;
        }
        height=sum/total;
    }
    if(abs(height+b.center[2])>1.25)return false;
    int quadrants[4]{};
    for(auto& p:bottom.points){
        if(abs(p.z-height-top.slopes.dot(bottom.position(p)))>.25)continue;
        if(abs(p.u)>.12*b.half[0]&&abs(p.v)>.12*b.half[1])
            quadrants[int(p.u>0)+int(p.v>0)*2]++;
    }
    if(count_if(begin(quadrants),end(quadrants),[](int n){return n>=4;})<3)return false;
    bottom.assess(height,rotation);
    return bottom.accepted&&bottom.summary.coverage>=10&&bottom.summary.rms<.16;
}

inline void fitFaces(const Cloud& part,const Bounds& b,const string& base,Result& result,
                     const Cloud& underside,const Cloud& meshBase,int phase){
    array<Wall,5> faces;
    vector<int> active;
    auto& warnings=result.warnings;
    for(int i=0;i<5;i++)faces[i].collect(part,b.half,i/2,(i==4||i%2)?1:-1,phase);
    for(int i:{0,2}){
        auto& a=faces[i];auto& q=faces[i+1];
        if(!a.found||!q.found){
            warnings.push_back("Missing or weak opposing faces on axis "+to_string(i/2+1)+".");
            continue;
        }
        V d=a.estimate-q.estimate;
        if(hypot(d[0],d[1])>.045){
            warnings.push_back("Opposing faces appear to taper on axis "+to_string(i/2+1)+".");
            continue;
        }
        active.push_back(i);active.push_back(i+1);
    }
    if(faces[4].found)active.push_back(4);else warnings.push_back("No reliable top face.");
    // Free offsets for each wall. Only the normal directions are shared.
    vector<Equation> equations;Coef coeff{};
    for(int i:active){
        auto& face=faces[i];V axis{};axis[face.axis]=1;
        coeff[i]=face.estimate[2];
        for(auto& site:face.points){
            V jac=face.position(site).cross(axis);
            Coef row{};row[i]=1;
            for(int j=0;j<3;j++)row[5+j]=jac[j];
            equations.push_back({row,site.z});
        }
    }
    bool solved=solve(equations,coeff);
    V rotation(coeff[5],coeff[6],coeff[7]);
    if(!solved||length(rotation)>.065){
        warnings.push_back("No stable rectangular orientation.");return;
    }
    result.angles=rotation*(180/CV_PI);
    for(int i:active)faces[i].assess(coeff[i],rotation);
    auto& sizes=result.sizes;
    for(int i:{0,2}){
        auto& a=faces[i];auto& q=faces[i+1];
        if(!a.accepted||!q.accepted)continue;
        sizes.push_back({"opposing faces",(q.offset-a.offset)/a.normalLength,{a.summary,q.summary},i/2});
    }
    auto& top=faces[4];
    if(!top.accepted)return;
    size_t above=0;
    for(auto q:part)above+=q[2]-V(q).dot(top.slopes)-top.offset>.85;
    if(above>part.size()*.01||top.summary.coverage<6){
        warnings.push_back("Insufficient evidence for a top above the side walls. Height withheld.");
        return;
    }
    result.top=b.center[2]+top.offset;
    if(base=="auto"||base=="underside"){
        Wall raw,bottom;
        bool scanned=lowerFace(underside,b,top,rotation,raw,phase);
        if(scanned&&result.mesh){
            scanned=lowerFace(meshBase,b,top,rotation,bottom,phase)&&abs(bottom.offset-raw.offset)<.18;
        }
        if(scanned){
            auto& lower=result.mesh?bottom:raw;
            result.undersideObserved=true;
            sizes.push_back({"top to scanned underside",(top.offset-lower.offset)/top.normalLength,
                             {top.summary,lower.summary}});
            warnings.push_back("Height includes alignment uncertainty from the reversed pass. Check the picked landmarks.");
            return;
        }
        if(base=="underside"){
            warnings.push_back("No reliable opposite face in a reversed pass. Height withheld.");
            return;
        }
        if(!underside.empty())warnings.push_back("The reversed pass had too little flat underside coverage.");
    }
    if(base!="markers"&&result.support.usable){
        sizes.push_back({"top to surrounding support",(result.top-result.support.z)/top.normalLength,{top.summary}});
        warnings.push_back("Height assumes direct contact with the surrounding support. Underside not observed.");
    }else if(base=="support"){
        warnings.push_back("Support not established. Height withheld.");
    }else{
        sizes.push_back({"top to marker plane",result.top,{top.summary}});
        warnings.push_back("Height assumes the marker plane is flush with the base. Underside not observed.");
    }
}

inline Result measure(const Capture& scan,const Cloud* mesh=nullptr,
                      const vector<cv::Vec3i>* faces=nullptr,V meshOffset=V{},
                      double radius=62,const string& base="auto"){
    if(!(radius>=1&&radius<=250))throw runtime_error("Block radius must be between 1 and 250 mm");
    if(base!="auto"&&base!="support"&&base!="markers"&&base!="underside")throw runtime_error("Unknown base reference");
    if(!scan.samples||scan.world.size()<4)throw runtime_error("Open a registered scan first");
    Result out;out.mesh=mesh!=nullptr;
    V origin=meanPt(scan.world),vals;M cov=M::zeros(),axes;
    for(V p:scan.world)cov+=(p-origin)*(p-origin).t();
    if(!cv::eigen(cov,vals,axes)||vals[1]<1)throw runtime_error("Tracking markers do not define a plane");
    V n(axes(2,0),axes(2,1),axes(2,2));
    if(n[2]>0)n=-n;
    V x=cv::normalize(V(0,1,0).cross(n));
    if(length(x)<.99)x=cv::normalize(V(1,0,0).cross(n));
    V y=n.cross(x);
    M local(x[0],x[1],x[2],y[0],y[1],y[2],n[0],n[1],n[2]);
    Points dots;vector<double> errors;
    for(V p:scan.world){
        V q=local*(p-origin);dots.push_back(q);errors.push_back(abs(q[2]));
    }
    out.markerP95=quantile(errors,.95);
    if(out.markerP95>.5)out.warnings.push_back("Marker plane varies by more than 0.5 mm. Check plate and tracking.");
    Cloud part,table,underside,meshBase;
    double r2=radius*radius;
    auto sample=[&](V p,bool object,bool support,Cloud* below){
        double d=p[0]*p[0]+p[1]*p[1];
        if(below&&p[2]>-2&&p[2]<4&&d<r2)below->emplace_back(p);
        if(support&&abs(p[2])<1.35&&d<.95*.95*r2)table.emplace_back(p);
        if(object&&p[2]>2&&p[2]<100&&d<r2)part.emplace_back(p);
    };
    for(auto& f:scan.frames){
        Pose transform{local*f.pose.R,local*(f.pose.t-origin)};
        bool reversed=f.flipped&&transform.t[2]<-25&&transform.R(2,2)>.1;
        for(P p:f.xyz)sample(transform(V(p)),!mesh,f.suppliesSupport(),reversed?&underside:nullptr);
    }
    if(mesh){
        if(!faces||faces->empty())throw runtime_error("Block check needs a triangle mesh");
        vector<unsigned char> used(mesh->size());
        for(auto tri:*faces)for(int j:tri.val){
            if(j<0||j>=int(used.size()))throw runtime_error("Invalid triangle at measurement");
            used[j]=1;
        }
        for(size_t i=0;i<mesh->size();i++)if(used[i])
            sample(local*(V((*mesh)[i])+meshOffset-origin),true,false,underside.empty()?nullptr:&meshBase);
    }
    Bounds b;
    if(!b.fit(part,radius,out))return out;
    for(Cloud* q:{&underside,&meshBase})for(P& p:*q)p=P(b.rotate(V(p))-b.center);
    // Sparse bevels can change the result when they sit exactly on a cell
    // boundary. Shift the local sampling origin through a 3 by 3 grid. These
    // fits reuse observations and do not constitute independent repeats.
    array<Result,9> trials;
    cv::parallel_for_(cv::Range(0,9),[&](cv::Range range){
        for(int i=range.start;i<range.end;i++){
            auto& r=trials[i];r.mesh=out.mesh;
            r.support=fitSupport(table,dots,b,radius,i);
            fitFaces(part,b,base,r,underside,meshBase,i);
        }
    });
    auto& first=trials.front();
    out.support=first.support;out.angles=first.angles;
    out.warnings.insert(out.warnings.end(),first.warnings.begin(),first.warnings.end());
    for(auto& d:first.sizes){
        vector<pair<double,int>> matches;
        for(int i=0;i<int(trials.size());i++)for(auto& other:trials[i].sizes)
            if(other.axis==d.axis&&other.kind==d.kind)matches.emplace_back(other.mm,i);
        sort(matches.begin(),matches.end());
        if(matches.size()<6||matches.back().first-matches.front().first>.25){
            out.warnings.push_back(d.axis==2?"Height changes across grids. Height withheld.":
                                                "Unstable opposite faces. Width withheld.");
            continue;
        }
        auto& middle=trials[matches[matches.size()/2].second];
        for(auto candidate:middle.sizes)if(candidate.axis==d.axis){
            candidate.first=d.mm;
            candidate.low=matches.front().first;
            candidate.high=matches.back().first;
            candidate.gridCount=int(matches.size());
            candidate.mm=.5*(matches[matches.size()/2].first+matches[(matches.size()-1)/2].first);
            if(candidate.high-candidate.low>.05)
                out.warnings.push_back("Patch placement changes this measurement by over 0.05 mm. Revisit sparse areas.");
            if(candidate.axis==2){
                out.support=middle.support;out.top=middle.top;out.undersideObserved=middle.undersideObserved;
            }
            out.sizes.push_back(move(candidate));
        }
    }
    if(any_of(out.sizes.begin(),out.sizes.end(),[](auto& d){return d.minArea()<25;}))
        out.warnings.push_back("Sparse flat areas. Rims and chamfers can still bias these dimensions.");
    if(out.sizes.size()==3){
        sort(out.sizes.begin(),out.sizes.end(),[](auto& a,auto& b){return a.mm<b.mm;});
        out.warnings.push_back(out.undersideObserved?"Diagnostic fits only. Residuals exclude systematic and pass alignment errors.":
                              "Diagnostic fits only. Residuals exclude systematic errors and unknown base contact.");
    }else out.warnings.push_back("Incomplete face coverage. No reference assignment.");
    return out;
}
// The extra fit is done on demand, outside the capture and fusion loops.
inline Result check(const Capture& scan,const Cloud* mesh=nullptr,
                    const vector<cv::Vec3i>* faces=nullptr,V meshOffset=V{},
                    double radius=62,const string& base="auto"){
    if(!mesh)return measure(scan,nullptr,nullptr,V{},radius,base);
    auto result=measure(scan,mesh,faces,meshOffset,radius,base);
    result.comparePoints(measure(scan,nullptr,nullptr,V{},radius,base));
    return result;
}
} // namespace gauge
