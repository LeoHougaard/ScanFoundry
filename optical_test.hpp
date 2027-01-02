// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "gauge.hpp"
#include "sampling.hpp"
#include "stereo.hpp"
#include "turntable.hpp"

// Offline fixture. Generate the two rectified images by intersecting the
// illumination rays with solid geometry, then run the normal native code.
// No USB controller, active correction, retained frames or mesh export.
namespace optical {
struct Part {
    V half;
    double floor=-.3,edge=.45,bore=4.2,bevel=.85;
    bool drilled=true;
    V center()const{return V(0,0,half[2]+floor);}
    // A box clipped by the twelve edge bevels. The face axes are rotated
    // with the workpiece, not inferred from a reconstructed mesh.
    bool interval(V o,V d,double& enter,double& leave,V& face)const{
        auto clip=[&](double p,double q,double limit,V n){
            if(abs(q)<1.e-12)return p<=limit;
            double t=(limit-p)/q;
            if(q<0){
                if(t>enter){enter=t;face=n;}
            }else if(t<leave)leave=t;
            return enter<=leave;
        };
        for(int i=0;i<3;i++)for(int side:{-1,1}){
            V u{};u[i]=side;
            if(!clip(side*o[i],side*d[i],half[i],u))return false;
        }
        for(int j=0;j<3;j++)for(int i=0;i<j;i++)
            for(int a:{-1,1})for(int b:{-1,1}){
                V n{};n[i]=a;n[j]=b;
                if(!clip(a*o[i]+b*o[j],a*d[i]+b*d[j],half[i]+half[j]-edge,n*.7071067811865475))return false;
            }
        return true;
    }
    // Three perpendicular grids of through bores, including countersinks.
    // Positive gap is inside a hole. The gradient points into the opening.
    double cavity(V q,V& gradient,bool& flare)const{
        if(!drilled)return -1.;
        V r=q;
        r[0]-=clamp(cvRound(q[0]*2.5/half[0]),-2,2)*half[0]/2.5;
        r[2]-=clamp(cvRound(q[2]*1.5/half[2]),-1,1)*half[2]/1.5;
        double best=-1.e3;
        for(int axis=0;axis<3;axis++){
            int u=(axis+1)%3,v=(axis+2)%3;
            double radial=sqrt(r[u]*r[u]+r[v]*r[v]);
            double extra=max(0.,abs(q[axis])-half[axis]+bevel);
            double gap=bore+extra-radial;
            if(gap<=best)continue;
            best=gap;flare=extra>0;
            gradient[u]=-r[u]/max(1.e-12,radial);
            gradient[v]=-r[v]/max(1.e-12,radial);
            gradient[axis]=flare?copysign(1.,q[axis]):0.;
        }
        return best;
    }
    bool intersect(V o,V d,double& time,V& face,bool& rim)const{
        o-=center();
        double t=0.,end=time;
        if(!interval(o,d,t,end,face)||end<=0)return false;
        rim=abs(face[0])+abs(face[1])+abs(face[2])>1.2;
        if(drilled){
            // Safe step for both straight bores and 45 degree countersinks.
            double scale=.703/length(d);
            V g;bool cone=false;int i=0;
            while(i<90){
                double a=cavity(o+t*d,g,cone);
                if(a<.002){
                    if(i){face=cv::normalize(g);rim=cone;}
                    break;
                }
                t+=scale*a;
                if(t>end)return false;
                i++;
            }
            if(i==90)return false;
        }
        time=t;return true;
    }
    bool visible(V eye,V p)const{
        V n;bool rim;double t=1.-.025/max(1.,length(p-eye));
        return !intersect(eye,p-eye,t,n,rim);
    }
};

struct Returns {
    vector<double> error,flat,rim;
    int withoutTruth=0;
    void record(const Sample& scan,const vector<V>& truth,const vector<unsigned char>& kind,const Stereo& cam){
        for(size_t k=0;k<scan.xyz.size();k++){
            V p=scan.xyz[k];int row=cvRound(cam.fx*p[1]/p[2]+cam.cy);
            int i=scan.stripe[k]*Stereo::H+row;
            if(i<0||i>=int(truth.size())||!kind[i]){withoutTruth++;continue;}
            if(kind[i]==1)continue;
            double e=length(p-truth[i]);
            error.push_back(e);(kind[i]==3?rim:flat).push_back(e);
        }
    }
    string json(){
        ostringstream out;
        out<<"{\"samples\":"<<error.size()<<",\"without_reference\":"<<withoutTruth;
        auto distances=[&](string prefix,vector<double>& values){
            if(values.empty())return;
            out<<",\""<<prefix<<"median_mm\":"<<gauge::quantile(values,.50)
               <<",\""<<prefix<<"p95_mm\":"<<gauge::quantile(values,.95);
        };
        distances("",error);distances("flat_",flat);distances("bevel_",rim);
        out<<"}";return out.str();
    }
};

struct Rig {
    Stereo cam;
    Part part;
    V z,axisX{1.,0.,0.},axisY,center;
    Points markers;
    cv::RNG rng;
    bool metal,mixed;
    vector<V> truth;
    vector<unsigned char> kind;
    struct Ray{V o,d;};
    vector<Ray> beams;
    int seed;
    static constexpr int W=Stereo::W,H=Stereo::H;
    Rig(const fs::path& dir,int seed,double tilt,string material)
        :cam(dir),rng(2743+seed),metal(material=="metal"),mixed(material=="mixed"),seed(seed){
        part.drilled=material!="solid";
        part.half=seed==0?V(37.5,12.5,25):
            V(rng.uniform(33.,40.),rng.uniform(10.5,15.),rng.uniform(21.,27.));
        part.floor=-rng.uniform(.17,.46);
        double theta=tilt*CV_PI/180;
        z={0,-sin(theta),-cos(theta)};axisY=z.cross(axisX);
        center={rng.uniform(44.,61.),rng.uniform(12.,35.),rng.uniform(297.,345.)};
        for(int k=0;k<16;k++){
            double a=(k+.11*sin(k*2.32))*2*CV_PI/16.,r=rng.uniform(48.,58.);
            markers.push_back({r*cos(a),r*sin(a),0});
        }
        cam.metal=metal;cam.faintReturns=metal;cam.calibrating=true;cam.compareTargets=true;
        truth.resize(11*H);kind.resize(11*H);beams.resize(11*H);
        for(int id=0;id<11;id++)for(int y=0;y<H;y++){
            // Construct a physical straight ray per row from the factory
            // line locus at two distances. Only the renderer knows its
            // actual intersection with this particular part.
            auto at=[&](double depth){
                double disparity=(cam.fx/depth-cam.offset)/cam.invBase;
                auto p=cam.c[id][5*y/H];
                double u=620.;
                for(int it=0;it<4;it++){
                    double right=(p[0]*u+p[1]*y+p[3])*u+(p[2]*y+p[4])*y+p[5]-1.3+.12*sin(.6*id+.005*y+seed);
                    u-=(u-right-disparity)/(1.-2*p[0]*u-p[1]*y-p[3]);
                }
                return V((u-cam.cx)*depth/cam.fx,(y-cam.cy)*depth/cam.fx,depth);
            };
            auto a=at(235.),b=at(385.);
            V dir=(b-a)*(1./150.);
            beams[id*H+y]={a-235*dir,dir};
        }
    }
    M basis(double angle)const{
        V u=cos(angle)*axisX+sin(angle)*axisY;
        V v=z.cross(u);
        return M(u[0],u[1],u[2],v[0],v[1],v[2],z[0],z[1],z[2]);
    }
    double pixel(V p,int eye)const{
        return cam.cx+p[0]*cam.fx/p[2]-eye*(cam.fx/p[2]-cam.offset)/cam.invBase;
    }
    void render(double angle,Points& dots,Cloud& ideal){
        const M B=basis(angle);
        const V eyes[2]={B*(-center),B*(V(1./cam.invBase,0,0)-center)};
        cam.image.create(2*H,W,CV_8U);
        rng.fill(cam.image,cv::RNG::NORMAL,17.,1.25);
        // Render bright circular stickers, clipped separately in each view.
        for(auto dot:markers){
            bool both=true;
            for(int eye=0;eye<2;eye++){
                V q=center+B.t()*dot;
                if(!part.visible(eyes[eye],dot)){both=false;continue;}
                vector<cv::Point> ring;
                bool in=true;
                for(int k=0;k<40;k++){
                    double a=k*(2.*CV_PI/40);
                    V p=q+B.t()*V(3.*cos(a),3.*sin(a),0.);
                    double x=pixel(p,eye),y=cam.cy+p[1]*cam.fx/p[2];
                    if(x<1||y<1||x>W-2||y>H-2)in=false;
                    ring.emplace_back(cvRound(x*16),cvRound((y+H*eye)*16));
                }
                if(!in){both=false;continue;}
                cv::fillConvexPoly(cam.image,ring,cv::Scalar(rng.uniform(73.,133.)),cv::LINE_AA,4);
            }
            if(both)dots.push_back(center+B.t()*dot);
        }
        fill(kind.begin(),kind.end(),0);
        for(int id=0;id<11;id++)for(int y=5;y<H-5;y++){
            int index=id*H+y;
            auto beam=beams[index];
            V o=B*(beam.o-center),d=B*beam.d;
            if(d[2]>=-.05)continue;
            double depth=(part.floor-o[2])/d[2];
            V normal(0,0,1);bool rim=false;
            bool body=part.intersect(o,d,depth,normal,rim);
            if(!body){normal={0,0,1};rim=false;}
            V local=o+depth*d;
            if(depth<200||depth>400||hypot(local[0],local[1])>62.)continue;
            V p=beam.o+depth*beam.d;
            if(!body){
                bool target=false;
                for(auto mark:markers)if(length(mark-local)<3.8){target=true;break;}
                if(target)continue;
            }
            double incidence=max(0.,-cv::normalize(d).dot(normal));
            if(incidence<.03)continue;
            // The simulated finish is fixed to the part. Each turn mixes
            // bright and low-signal patches, even on one continuous face.
            bool dim=metal||(mixed&&sin(.23*local[0]+.09*local[2])+.4*cos(.29*local[1])<0);
            double gain=body?(dim?(rim?65.:10.):48.):(metal?21.:42.);
            gain*=.3+.95*incidence;
            if(body&&dim&&!rim){
                // Directional response on a machined face. Some areas are
                // near the signal floor while nearby bevels remain bright.
                gain*=.58+.25*sin(.29*local[1]+1.1*normal[0])+.6*pow(incidence,5);
            }
            bool both=true;
            for(int eye=0;eye<2;eye++){
                double u=pixel(p,eye);
                if(u<10||u>W-11||!part.visible(eyes[eye],local)){both=false;continue;}
                double cosine=normal.dot(cv::normalize(eyes[eye]-local));
                if(cosine<.02){both=false;continue;}
                double signal=gain*max(.15,1.+rng.gaussian(.20))*(.65+.6*cosine);
                double x0=u+rng.gaussian(.095);
                double sigma=1.35+.32*sin(.013*y+.56*id+.9*eye);
                auto row=cam.image.ptr<uchar>(y+eye*H);
                for(int x=int(x0)-7;x<=int(x0)+8;x++){
                    double q=(x-x0)/sigma;
                    row[x]=cv::saturate_cast<uchar>(row[x]+signal*exp(-.5*q*q));
                }
            }
            if(both){
                truth[index]=p;kind[index]=body?(rim?3:2):1;
                ideal.emplace_back(p);
            }
        }
        cv::GaussianBlur(cam.image,cam.image,{3,3},.62);
    }
    // Independent of the block fitter. Place the recovered mesh using the
    // marker map only (rigid transform, no scale and no object landmarks).
    // Sample visible outer faces on a fixed 0.4 mm grid of parallel rays.
    // Keep the outermost triangle even when a more convenient one lies behind
    // it. Exclude the intentionally cropped band at the bottom of the part.
    string surfaceCheck(const Mesh& mesh,const Points& world,const Points& ref)const{
        auto matches=nearest(world,ref,Pose{},3.);
        if(matches.size()<5)return "{\"error\":\"Insufficient marker agreement\"}";
        Pose pose=rigid(world,ref,matches);
        M map=basis(0.);
        Points local;local.reserve(mesh.points.size());
        for(P p:mesh.points)local.push_back(map*(pose(V(p))-center)-part.center());
        struct Stats{
            int sites=0,seen=0,within=0;
            vector<double> errors;
            void add(double value,double target){
                sites++;
                if(!isfinite(value))return;
                seen++;
                double e=abs(value-target);within+=e<=.15;
                errors.push_back(e);
            }
            string json(){
                ostringstream out;
                out<<"{\"sites\":"<<sites<<",\"hits\":"<<seen<<",\"within_015_mm\":"<<within;
                if(sites)out<<",\"coverage_pct\":"<<100.*seen/sites<<",\"within_015_pct\":"<<100.*within/sites;
                if(seen)out<<",\"median_mm\":"<<gauge::quantile(errors,.5)
                           <<",\"p95_mm\":"<<gauge::quantile(errors,.95);
                out<<"}";return out.str();
            }
        };
        Stats all,flat,bevel;
        int through=0,falseFills=0;
        ostringstream out;
        out<<"{\"marker_pairs\":"<<matches.size()<<",\"pitch_mm\":0.4,\"sides\":[";
        for(int side=0;side<5;side++){
            int axis=side/2,u=(axis+1)%3,v=(axis+2)%3;
            int sign=(side%2||axis==2)?1:-1;
            constexpr double step=.4;
            double height=part.half[axis];
            int w=int(floor(part.half[u]/step)),h=int(floor(part.half[v]/step));
            vector<double> depth(size_t(2*w+1)*(2*h+1),-INFINITY);
            for(auto f:mesh.faces){
                V a=local[f[0]],b=local[f[1]],c=local[f[2]];
                if(max({a[axis]*sign,b[axis]*sign,c[axis]*sign})<height-2.)continue;
                int x0=max(-w,int(ceil(min({a[u],b[u],c[u]})/step)));
                int x1=min( w,int(floor(max({a[u],b[u],c[u]})/step)));
                int y0=max(-h,int(ceil(min({a[v],b[v],c[v]})/step)));
                int y1=min( h,int(floor(max({a[v],b[v],c[v]})/step)));
                if(x0>x1||y0>y1)continue;
                b-=a;c-=a;
                double det=b[u]*c[v]-b[v]*c[u];
                if(abs(det)<1e-12)continue;
                for(int y=y0;y<=y1;y++)for(int x=x0;x<=x1;x++){
                    double du=x*step-a[u],dv=y*step-a[v];
                    double i=(du*c[v]-dv*c[u])/det,j=(dv*b[u]-du*b[v])/det;
                    if(i< -1.e-8||j< -1.e-8||i+j>1.00000001)continue;
                    auto& z=depth[(y+h)*(2*w+1)+x+w];
                    double value=sign*(a[axis]+i*b[axis]+j*c[axis]);
                    if(value>=height-2.)z=max(z,value);
                }
            }
            Stats face;
            for(int y=-h;y<=h;y++)for(int x=-w;x<=w;x++){
                V p{},d{},n;
                p[u]=x*step;p[v]=y*step;p[axis]=(height+3.)*sign;d[axis]=-sign;
                if(p[2]+part.center()[2]<2.)continue;
                double z=depth[(y+h)*(2*w+1)+x+w];
                double t=4.5;bool rim=false;
                if(!part.intersect(p+part.center(),d,t,n,rim)){
                    // Stay a safe distance inside each hole. Count only
                    // near-mouth bridges, not geometry from the far wall.
                    V q=p+4.*d;
                    if(part.drilled&&part.cavity(q,n,rim)>.5){
                        through++;
                        if(z>height-1.5)falseFills++;
                    }
                    continue;
                }
                double expected=height+3.-t;
                all.add(z,expected);face.add(z,expected);
                (rim?bevel:flat).add(z,expected);
            }
            out<<(side?",":"")<<face.json();
        }
        out<<"],\"all\":"<<all.json()<<",\"flats\":"<<flat.json()<<",\"bevels\":"<<bevel.json()
           <<",\"bore_sites\":"<<through<<",\"obstructed_bore_sites\":"<<falseFills<<"}";
        return out.str();
    }
    string evaluate(int frames,bool detailed){
        vector<Observation> old,newer,apparent,strong,metalOnly;
        int corrected=0,visibleCount=0,recovered=0;
        Capture ideal,observed;
        Returns previous,current;
        V trueSize=2.*part.half;
        array<double,3> nominal{trueSize[0],trueSize[1],trueSize[2]};
        sort(nominal.begin(),nominal.end());
        for(V a:markers)ideal.world.push_back(center+basis(0.).t()*a);
        observed.world=ideal.world;
        double start=nowSec();
        for(int k=0;k<frames;k++){
            // Use a cadence with a 0.42 to 0.70 s baseline available to
            // the native velocity estimator, even around 300 samples.
            double interval=120./frames;
            if(interval<.42&&interval*2>.70)interval=.45;
            double angle=k*(2*CV_PI/frames),seconds=interval*k;
            M R=rotation(z,-angle);Pose pose{R,center-R*center};
            Points dots;Cloud reference;
            render(angle,dots,reference);
            Sample markersFound;
            cam.targets(markersFound);
            corrected+=markersFound.correctedTargets;visibleCount+=int(markersFound.markers.size());
            Points initial;
            for(auto& t:markersFound.targetPairs)initial.emplace_back(t[0],t[1],t[2]);
            if(detailed){
                sampleFrame(reference,dots,metal,mixed);
                ideal.samples+=int(reference.size());
                ideal.frames.push_back({pose,move(reference),.08});
                if(mixed){
                    // Compare against the stronger legacy detector too,
                    // with exactly the same simulated images and markers.
                    cam.autoSurface=false;cam.metal=cam.faintReturns=cam.preciseStripes=true;
                    Sample control;
                    cam.stripes(control,200,400,{0,0,640,512});
                    sampleFrame(control.xyz,markersFound.markers,false,true);
                    metalOnly.push_back({seconds,markersFound.markers,move(control.xyz)});
                    cam.metal=cam.faintReturns=false;
                }
            }
            for(bool precise:{false,true}){
                Sample s;
                // In the mixed test keep stripe refinement, marker poses
                // and point budget identical. Vary only the detector.
                cam.preciseStripes=precise||mixed;
                cam.autoSurface=mixed&&precise;
                cam.stripes(s,200,400,{0,0,640,512});
                (precise?current:previous).record(s,truth,kind,cam);
                auto& visible=(precise||mixed)?markersFound.markers:initial;
                recovered+=s.recovered;
                if(detailed&&precise&&metal){
                    Cloud same(s.xyz.begin(),s.xyz.end()-s.recovered);
                    sampleFrame(same,visible,true);
                    strong.push_back({seconds,visible,move(same)});
                }
                sampleFrame(s.xyz,visible,precise&&metal,mixed);
                if(detailed&&precise){
                    observed.samples+=int(s.xyz.size());
                    observed.frames.push_back({pose,s.xyz,.08});
                    apparent.push_back({seconds,markersFound.apparent,s.xyz});
                }
                (precise?newer:old).push_back({seconds,visible,move(s.xyz)});
            }
        }
        ostringstream out;
        out<<setprecision(9)<<"{\"ok\":true,\"synthetic\":true,\"seed\":"<<seed<<",\"frames\":"<<frames
           <<",\"true_mm\":["<<nominal[0]<<","<<nominal[1]<<","<<nominal[2]<<"],\"support_height_mm\":"<<part.floor
           <<",\"plate_center_depth_mm\":"<<center[2]<<",\"angle_deg\":"<<acos(-z[2])*180/CV_PI
           <<",\"metal\":"<<(metal?"true":"false")<<",\"drilled\":"<<(part.drilled?"true":"false")
           <<",\"mixed\":"<<(mixed?"true":"false")
           <<",\"visible_markers\":"<<visibleCount<<",\"corrected_markers\":"<<corrected
           <<",\"extra_before_sampling\":"<<recovered<<",\"render_and_detect_s\":"<<nowSec()-start<<",\"laser\":{\"original\":"<<previous.json()
           <<",\"refined\":"<<current.json()<<"}";
        // Keep reconstruction settings fixed. No reference dimension enters
        // triangulation, tracking, sampling, cropping, meshing or fitting.
        auto inspect=[&](string name,const Capture& cap){
            out<<",\""<<name<<"\":{\"retained\":"<<cap.samples<<",\"views\":"<<cap.frames.size()
               <<",\"markers\":"<<cap.world.size()<<",\"max_gap_deg\":"<<cap.gap;
            auto raw=gauge::measure(cap,nullptr,nullptr,V{},62,"support");
            out<<",\"points\":"<<raw.json(nominal);
            try{
                Mesh mesh;mesh.part=true;mesh.surfels=true;mesh.pitch=.2;mesh.method=3;mesh.confidence=1.;
                if(mixed){mesh.part=false;mesh.autoPlate=true;mesh.detail.enabled=true;}
                mesh.build(cap,true,mixed?2.f:1.f,false);
                auto g=gauge::measure(cap,&mesh.points,&mesh.faces,V{},62,"support");
                out<<",\"surface\":"<<surfaceCheck(mesh,cap.world,ideal.world)
                   <<",\"triangles\":"<<mesh.faces.size()<<",\"largest_percent\":"<<mesh.largestPct
                   <<",\"boundary_edges\":"<<mesh.boundary<<",\"nonmanifold_edges\":"<<mesh.nonmanifold
                   <<",\"mesh\":"<<g.json(nominal);
            }catch(const exception& e){out<<",\"mesh_error\":"<<quoted(e.what());}
            out<<"}";
        };
        if(detailed){
            inspect("ideal",ideal);inspect("true_poses",observed);
            TableFit fit;Capture cap;
            if(fit.refine(apparent,cap))inspect("ellipse_centres",cap);
            if(metal){
                Capture control;
                if(TableFit().refine(strong,control))inspect("strong_only",control);
            }
            if(mixed){
                Capture control;
                if(TableFit().refine(metalOnly,control))inspect("metal_detector",control);
            }
        }
        for(bool better:{false,true}){
            string name=better?"refined":"original";
            auto& data=better?newer:old;
            TableFit fit;Capture cap;
            if(!fit.refine(data,cap)){
                out<<",\""<<name<<"\":{\"error\":\"No turntable lock\"}";
                continue;
            }
            inspect(name,cap);
        }
        out<<",\"total_s\":"<<nowSec()-start<<"}";return out.str();
    }
};

inline string test(const fs::path& dir,int frames,int seed,double angle,string material,bool detailed){
    if(!(angle>=22&&angle<=65)||seed<0||seed>100000||frames<180||frames>1500||
       (material!="metal"&&material!="matte"&&material!="solid"&&material!="mixed"))
        throw runtime_error("Use 180 to 1500 frames, a seed from 0 to 100000, 22 to 65 degrees, and metal, matte, mixed or solid");
    return Rig(dir,seed,angle,material).evaluate(frames,detailed);
}
} // namespace optical
