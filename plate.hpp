// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "stereo.hpp"
#include "turntable.hpp"
#include "plate_depth.hpp"
#include <map>
namespace plate {
struct Reading {
    int pitch=0,count=0,lines=0;
    double z=0,rx=0,ry=0,flat=0,ratio=0,epi=0,signedEpi=0;
    array<double,11> bias{};
    DepthReference reference;
    LightView light;
    array<double,2> spansXY{NAN,NAN};
    Points dots;
    string reason="Aim at the flat, patterned side";
};
struct Plane {
    V n{};double d=0;
    bool fit(const Cloud& points, Reading& r){
        if(points.size()<250)return false;
        mt19937 rng(472);int best=0;
        for(int i=0;i<66;i++){
            V p=points[rng()%points.size()],q=points[rng()%points.size()],s=points[rng()%points.size()];
            V u=(p-q).cross(p-s);
            if(length(u)<350)continue;
            u=cv::normalize(u);if(u[2]<0)u=-u;if(u[2]<.72)continue;
            double h=p.dot(u);int votes=0;
            for(size_t j=0;j<points.size();j+=4)votes+=abs(u.dot(V(points[j]))-h)<1.4;
            if(votes>best){n=u;d=h;best=votes;}
        }
        if(best<40)return false;
        for(double limit:{1.4,.8,.55}){
            Points good;
            for(auto p:points)if(abs(n.dot(V(p))-d)<limit)good.push_back(p);
            if(good.size()<max(200.,points.size()*.45))return false;
            V mean=meanPt(good),vals;M cov=M::zeros(),axes;
            for(V p:good)cov+=(p-mean)*(p-mean).t();
            cv::eigen(cov*(1./good.size()),vals,axes);
            if(vals[1]<190)return false;
            n={axes(2,0),axes(2,1),axes(2,2)};if(n[2]<0)n=-n;
            d=mean.dot(n);r.flat=sqrt(max(0.,vals[2]));
        }
        if(n[2]<.75)return false;
        r.z=d/n[2];r.rx=atan2(n[0],n[2])*180/CV_PI;r.ry=atan2(n[1],n[2])*180/CV_PI;
        return true;
    }
};

// Detect the central disks, ignoring surrounding code rings. Local contrast
// handles illumination falloff. Fit the ellipse on the original resolution.
inline Points disks(const cv::Mat& image){
    cv::Mat blur,mask,mean,normalized;
    // Laser-mode JPEG often has a black level near 16. Limit the bright
    // stripes before measuring disk contrast on a dark background.
    vector<int> levels;
    for(int y=72;y<950;y+=13)for(int x=100;x<1180;x+=13)
        levels.push_back(image.at<uchar>(y,x));
    auto mid=levels.begin()+levels.size()/2;
    nth_element(levels.begin(),mid,levels.end());
    if(*mid<35){
        double gain=clamp(52./max(2,*mid-16),3.,24.);
        image.convertTo(normalized,CV_8U,gain,85.-gain*(*mid));
        cv::threshold(normalized,normalized,120,120,cv::THRESH_TRUNC);
    }else normalized=image;
    cv::GaussianBlur(normalized,blur,{5,5},1.35);
    cv::blur(blur,mean,{47,47});
    cv::subtract(mean,blur,mask);
    cv::threshold(mask,mask,*mid<35?15:4,255,cv::THRESH_BINARY);
    cv::morphologyEx(mask,mask,cv::MORPH_OPEN,cv::getStructuringElement(cv::MORPH_ELLIPSE,{5,5}));
    vector<vector<cv::Point>> curves;
    cv::findContours(mask,curves,cv::RETR_LIST,cv::CHAIN_APPROX_NONE);
    Points out;
    for(auto& c:curves){
        if(c.size()<22||c.size()>160)continue;
        auto f=cv::fitEllipse(c);
        double w=f.size.width,h=f.size.height;
        if(w<8||h>47||w<h*.65||f.center.x<24||f.center.x>1256||f.center.y<24||f.center.y>1000)continue;
        double roundness=cv::contourArea(c)/(.25*CV_PI*w*h);
        if(roundness<.83||roundness>1.12)continue;
        int x=cvRound(f.center.x),y=cvRound(f.center.y);
        if(blur.at<uchar>(y,x)+3>mean.at<uchar>(y,x))continue;
        out.emplace_back(f.center.x,f.center.y,sqrt(w*h));
    }
    if(out.size()>350)out.clear();
    return out;
}

// Vote for a two-dimensional integer lattice in 3D. Translation and rotation
// of the plate are free. No correspondences are inferred from image order.
struct Grid {
    map<pair<int,int>,int> ids;
    int pitch=0;
    vector<double> spans;
    void solve(const Points& pts,const vector<double>& diam,V normal,int step){
        pitch=step;
        double expected=step==20?3.:6.;
        vector<int> eligible;
        for(int i=0;i<int(pts.size());i++)if(abs(diam[i]-expected)<expected*.32)eligible.push_back(i);
        if(eligible.size()<12)return;
        for(int i:eligible)for(int j:eligible){
            if(i==j)continue;
            V e=pts[j]-pts[i];e-=normal*normal.dot(e);
            if(abs(length(e)-step)>.9)continue;
            e=cv::normalize(e);V t=normal.cross(e);
            map<pair<int,int>,int> grid;
            for(int k:eligible){
                V q=pts[k]-pts[i];
                double a=q.dot(e),b=q.dot(t);
                int u=cvRound(a/step),v=cvRound(b/step);
                if(hypot(a-u*step,b-v*step)<1.7)grid[{u,v}]=k;
            }
            if(grid.size()>ids.size())ids=move(grid);
        }
        set<int> rows,cols;
        for(auto [uv,i]:ids){rows.insert(uv.first);cols.insert(uv.second);}
        if(min(rows.size(),cols.size())<3||ids.size()<12){ids.clear();return;}
        for(auto [uv,i]:ids)for(auto [ab,j]:ids)if(i<j){
            double nominal=step*hypot(uv.first-ab.first,uv.second-ab.second);
            if(nominal>=65)spans.push_back(length(pts[i]-pts[j])/nominal);
        }
        if(spans.size()<15)ids.clear();
    }
};
inline Reading measure(Stereo& cam,Sample& sample){
    Plane plane;Reading r;
    if(!plane.fit(sample.xyz,r))return r;
    r.reason="Keep the pattern centered in both cameras";
    if(r.z<215||r.z>385)return r;
    auto L=disks(cam.image.rowRange(0,1024)),R=disks(cam.image.rowRange(1024,2048));
    if(min(L.size(),R.size())<12)r.reason="Few dots. Use even light and avoid glare";
    Points pts;vector<double> diameter,vertical;vector<cv::Point> pixels;
    for(V a:L){
        V ray((a[0]-cam.cx)/cam.fx,(a[1]-cam.cy)/cam.fx,1);
        double z=plane.d/ray.dot(plane.n);
        double right=a[0]-(cam.fx/z-cam.offset)/cam.invBase;
        int best=-1;double cost=7.;
        for(int j=0;j<int(R.size());j++){
            V b=R[j];double score=hypot(b[0]-right,2*(a[1]-b[1]));
            if(score<cost&&abs(a[2]-b[2])<5&&abs(a[1]-b[1])<2){cost=score;best=j;}
        }
        if(best<0)continue;
        V b=R[best],p=cam.xyz(a[0],b[0],a[1]);
        if(abs(p.dot(plane.n)-plane.d)>1.6)continue;
        pts.push_back(p);diameter.push_back(.5*(a[2]+b[2])*p[2]/cam.fx);
        vertical.push_back(b[1]-a[1]);
        pixels.emplace_back(cvRound(a[0]*.5),cvRound(a[1]*.5));
    }
    Grid small,large;
    small.solve(pts,diameter,plane.n,20);large.solve(pts,diameter,plane.n,25);
    auto &grid=small.ids.size()>large.ids.size()?small:large;
    if(grid.ids.empty()||min(small.ids.size(),large.ids.size())*2>=grid.ids.size())return r;
    // The same perspective shift affects the central disks on the supplied
    // calibration grids. Identify the pitch first, then correct only the
    // selected centres and recompute the long metric spans.
    double radius=grid.pitch==20?1.5:3.;
    for(auto [uv,i]:grid.ids)pts[i]=target::circleCenter(pts[i],plane.n,radius);
    grid.spans.clear();
    array<vector<double>,2> spans;
    for(auto [uv,i]:grid.ids)for(auto [ab,j]:grid.ids)if(i<j){
        double nominal=grid.pitch*hypot(uv.first-ab.first,uv.second-ab.second);
        if(nominal<65)continue;
        auto q=pts[i]-pts[j];double ratio=length(q)/nominal;
        grid.spans.push_back(ratio);
        for(int axis=0;axis<2;axis++)if(abs(q[axis])>2*abs(q[1-axis]))
            spans[axis].push_back(ratio);
    }
    for(int j=0;j<2;j++)if(spans[j].size()>=6)r.spansXY[j]=median(spans[j]);
    vector<double> errors,signedErrors;
    for(auto [uv,i]:grid.ids){
        if(!sample.preview.empty())cv::circle(sample.preview,pixels[i],8,{180,235,60,255},2,cv::LINE_AA);
        r.dots.push_back(pts[i]);errors.push_back(abs(vertical[i]));signedErrors.push_back(vertical[i]);
    }
    r.epi=median(errors);r.signedEpi=median(signedErrors);
    r.ratio=median(grid.spans);r.count=int(grid.ids.size());r.pitch=grid.pitch;
    if(r.epi>.7||abs(r.ratio-1)>.012){r.reason="Dot alignment uncertain. Check focus and glare";return r;}
    if(r.flat>.29){r.reason="Use a clean plate on a firm flat surface";return r;}
    array<vector<double>,11> residual;
    for(size_t i=0;i<sample.xyz.size();i++){
        V p=sample.xyz[i];double e=plane.n.dot(p)-plane.d;
        if(abs(e)<.65)residual[sample.stripe[i]].push_back(cam.fx*e/(cam.invBase*plane.d*p[2]));
    }
    r.bias.fill(NAN);
    for(int i=0;i<11;i++)if(residual[i].size()>=25){r.bias[i]=median(residual[i]);r.lines++;}
    r.reference.measure(r.dots,sample,cam.fx,cam.invBase,r.light);
    r.reason=r.lines<8?"Center more laser lines on the plate":"";
    return r;
}

// Five fit views and three independent check views. Heights are measured
// along the left rectified optical axis. Angles are in camera coordinates.
inline const array<V,8> goals={V(300,0,0),V(250,0,0),V(350,0,0),V(300,14,0),
                              V(300,-14,0),V(275,0,13),V(325,0,-13),V(300,0,0)};
inline string fmt(double x,int digits=0){ostringstream o;o<<fixed<<setprecision(digits)<<x;return o.str();}
struct Routine {
    vector<Reading> views,hold;
    double since=0;
    int pitch=0;
    string guidance="Center the plate",summary;
    string previous;
    Correction candidate;
    DepthValidation depth;
    LightPlanes planes;
    bool directionConflict=false;
    bool offer=false;
    double before=0,after=0,lineBefore=0,lineAfter=0;
    bool complete()const{return views.size()==goals.size();}
    static Reading combine(const vector<Reading>& samples){
        Reading r=samples.back();r.dots.clear();
        auto center=[&](auto get){
            vector<double> a;
            for(auto &v:samples)if(isfinite(get(v)))a.push_back(get(v));
            return a.size()>=samples.size()*.6?median(a):numeric_limits<double>::quiet_NaN();
        };
        r.ratio=center([](auto& a){return a.ratio;});
        r.epi=center([](auto& a){return a.epi;});
        r.signedEpi=center([](auto& a){return a.signedEpi;});
        r.flat=center([](auto& a){return a.flat;});
        r.reference.rms=center([](auto& a){return a.reference.rms;});
        for(int j=0;j<2;j++)r.spansXY[j]=center([j](auto& a){return a.spansXY[j];});
        // Keep an entire frame close to the median pose. Never use a
        // verification pose to select a better-looking training example.
        double z=center([](auto& a){return a.z;});
        double best=1.e6;
        for(auto& a:samples)if(a.light.d&&abs(a.z-z)<best){
            best=abs(a.z-z);r.light=a.light;
        }
        for(int i=0;i<11;i++){
            r.bias[i]=center([i](auto& a){return a.bias[i];});
            r.reference.bias[i]=center([i](auto& a){return a.reference.bias[i];});
        }
        return r;
    }
    void evaluate(const Correction& active){
        if(!complete())throw runtime_error("Incomplete calibration");
        offer=false;
        previous=active.id;
        candidate=active;
        planes.evaluate(views);
        directionConflict=false;
        vector<double> sizes;
        for(int i=0;i<5;i++)sizes.push_back(views[i].ratio);
        double scale=1/median(sizes);
        auto scaleError=[&](double s){
            double sum=0;
            for(int i=5;i<8;i++)sum+=pow(100*(s*views[i].ratio-1),2);
            return sqrt(sum/3);
        };
        before=after=scaleError(active.scale);
        bool good=abs(scale-1)<=.005 && scaleError(scale)+.015<min(before,scaleError(1.))*.85;
        for(int i=5;i<8;i++)if(abs(scale*views[i].ratio-1)>min(.0015,abs(active.scale*views[i].ratio-1)+.0001))good=false;
        for(int i=5;i<8;i++){
            const auto& spans=views[i].spansXY;
            if(abs(spans[0]-spans[1])>.003)directionConflict=true;
            for(double a:spans)if(isfinite(a)&&abs(a*scale-1)>abs(a*active.scale-1)+.0006)
                good=false;
        }
        if(good){candidate.scale=scale;after=scaleError(scale);offer=true;}
        // Estimate the relative disparity of individual laser lines. The
        // fitted plane removes the common tilt and depth, so no absolute
        // depth offset is inferred from flatness alone.
        array<double,11> b{};
        bool valid=true;
        for(int j=0;j<11;j++){
            vector<double> e;
            for(int i=0;i<5;i++)if(isfinite(views[i].bias[j]))e.push_back(views[i].bias[j]);
            int held=0;
            for(int i=5;i<8;i++)held+=isfinite(views[i].bias[j]);
            if(e.size()<3||held<2){valid=false;continue;}
            b[j]=median(e);
            if(abs(b[j])>.7)valid=false;
        }
        auto error=[&](int i,const array<double,11>& adj){
            double ss=0;int count=0;
            for(int j=0;j<11;j++)if(isfinite(views[i].bias[j])){
                ss+=pow(views[i].bias[j]-adj[j],2);count++;
            }
            return count>=8?sqrt(ss/count):1e3;
        };
        auto previousRelative=active.bias;
        for(double& x:previousRelative)x-=active.common;
        double next=0;lineBefore=0;
        for(int i=5;i<8;i++){
            double e=error(i,b),prev=error(i,previousRelative);
            lineBefore+=prev/3;next+=e/3;
            if(e>min({prev,error(i,{}),.35}))valid=false;
        }
        lineAfter=lineBefore;
        bool scaleAccepted=offer;
        if(valid&&next+.015<.8*lineBefore){
            Correction fitted=candidate;
            for(int j=0;j<11;j++)fitted.bias[j]=b[j]+active.common;
            if(fitted.valid()){offer=true;candidate=fitted;lineAfter=next;}
        }
        depth.evaluate(views,active,candidate);
        if(depth.improved)offer=true;
        if(depth.available && depth.after>depth.before+.01){
            // A relative fit can look better while drifting from the dots.
            candidate.bias=active.bias;candidate.common=active.common;
            offer=scaleAccepted;lineAfter=lineBefore;depth.after=depth.before;
        }
        summary=offer?"Improvement on check views":"Keep current settings";
        if(after>.15||lineAfter>.35||directionConflict||(depth.available&&depth.after>.35)){
            offer=false;candidate=active;after=before;lineAfter=lineBefore;
            depth.after=depth.before;depth.improved=false;
            summary=directionConflict?"Grid axes disagree. Repeat the check.":"Large residuals. Repeat the check.";
        }
    }
    bool steady(const Reading& r)const{
        if(hold.empty())return true;
        auto &a=hold.front();
        if(abs(r.z-a.z)>1.3||abs(r.rx-a.rx)>.55||abs(r.ry-a.ry)>.55)return false;
        return nearest(r.dots,a.dots,Pose{},2.5).size()>=min(a.dots.size(),r.dots.size())*.65;
    }
    void update(Reading r,double now,cv::Mat& preview){
        if(complete())return;
        V goal=goals[views.size()];
        double dx=goal[1]-r.rx,dy=goal[2]-r.ry;
        bool ready=false;
        if(!r.z)guidance=r.reason;
        else if(abs(goal[0]-r.z)>12)guidance=goal[0]>r.z?"Raise the scanner":"Lower the scanner";
        else if(abs(dx)>4)guidance=dx>0?"Tip the right end down":"Tip the left end down";
        else if(abs(dy)>4)guidance=dy>0?"Tilt toward the bottom of the image":"Tilt toward the top of the image";
        else if(!r.reason.empty())guidance=r.reason;
        else if(pitch&&r.pitch!=pitch)guidance="Pattern changed. Return to the same plate";
        else if(!steady(r))guidance="Slow down and hold still";
        else {ready=true;guidance="Hold still";}
        if(!ready)hold.clear();
        else{
            if(hold.empty())since=now;
            hold.push_back(r);
            if(hold.size()>=7&&now-since>=.8){
                auto v=combine(hold);
                int good=0;for(auto b:v.bias)good+=isfinite(b);
                if(good>=8){
                    views.push_back(v);pitch=r.pitch;
                    guidance=complete()?"Checking calibration...":"Captured   /   Next position";
                }else guidance="Keep the plate centered";
                hold.clear();
            }
        }
        if(preview.empty())return;
        using namespace cv;
        Scalar mint(180,235,70,255),ink(34,26,20,255),white(245,245,240,255),gold(60,188,255,255);
        auto label=[&](string s,int x,int y,double scale,Scalar color,int weight=1){
            putText(preview,s,{x,y},FONT_HERSHEY_SIMPLEX,scale,color,weight,LINE_AA);
        };
        rectangle(preview,Rect(0,0,640,82),ink,FILLED);
        label(string(views.size()<5?"CALIBRATE":"VERIFY")+"    "+to_string(views.size())+" / 8",16,24,.53,mint);
        label(to_string(r.count)+" dots     "+to_string(r.lines)+" lines",424,24,.5,white);
        label(guidance,16,57,guidance.size()>38?.57:.77,white,2);
        for(int i=0;i<8;i++)rectangle(preview,Rect(16+i*77,70,71,5),i<int(views.size())?mint:Scalar(85,76,65,255),FILLED);
        if(!hold.empty())rectangle(preview,Rect(16+int(views.size())*77,70,1+int(70*min(1.,(now-since)/.8)),5),gold,FILLED);
        rectangle(preview,Rect(0,434,640,78),ink,FILLED);
        label("Height   "+(r.z?fmt(r.z):"--")+" / "+fmt(goal[0])+" mm",16,464,.58,abs(goal[0]-r.z)<=12?mint:white);
        label("Tilt   L/R "+fmt(r.rx)+"    F/B "+fmt(r.ry)+" deg",16,495,.53,white);
        label("Move dot into ring",344,477,.47,white);
        circle(preview,{560,473},11,mint,2,LINE_AA);
        if(r.z)circle(preview,{560+int(clamp(-dx*2.5,-51.,51.)),473+int(clamp(-dy*2.5,-29.,29.))},6,ready?mint:gold,FILLED,LINE_AA);
    }
    string json()const{
        ostringstream s;s<<setprecision(9)<<"{\"previous_profile\":"<<quoted(previous)<<",\"result\":"<<quoted(summary)<<",\"pitch_mm\":"<<pitch<<",\"views\":[";
        auto number=[&](double v){if(isfinite(v))s<<v;else s<<"null";};
        auto arrayValues=[&](const auto& a){
            s<<"[";
            for(size_t j=0;j<a.size();j++){if(j)s<<",";number(a[j]);}
            s<<"]";
        };
        for(size_t i=0;i<views.size();i++){
            auto &v=views[i];
            s<<(i?",":"")<<"{\"held_out\":"<<(i>=5?"true":"false")<<",\"height_mm\":"<<v.z<<",\"tilt_deg\":["<<v.rx<<","<<v.ry
             <<"],\"dots\":"<<v.count<<",\"lines\":"<<v.lines<<",\"epipolar_median_px\":"<<v.epi<<",\"plane_rms_mm\":"<<v.flat
             <<",\"signed_right_minus_left_px\":"<<v.signedEpi<<",\"span_ratio\":"<<v.ratio;
            s<<",\"dot_plane_rms_mm\":";number(v.reference.rms);
            s<<",\"span_ratio_by_camera_xy\":";arrayValues(v.spansXY);
            s<<",\"light_view\":";v.light.json(s);
            s<<",\"relative_disparity_px\":";arrayValues(v.bias);
            s<<",\"dot_plane_disparity_px\":";arrayValues(v.reference.bias);s<<"}";
        }
        s<<"],\"offer\":"<<(offer?"true":"false")<<",\"span_rms_mm_per_100mm\":["<<before<<","<<after
         <<"],\"line_residual_px\":["<<lineBefore<<","<<lineAfter<<"],\"candidate_scale\":"<<candidate.scale<<",\"disparity_px\":[";
        for(int i=0;i<11;i++)s<<(i?",":"")<<candidate.bias[i];
        s<<"],\"common_px\":"<<candidate.common<<",\"depth_shift_accepted\":"<<(depth.improved?"true":"false")
         <<",\"dot_plane_residual_px\":";
        if(depth.available)s<<"["<<depth.before<<","<<depth.after<<"]";else s<<"null";
        s<<",\"grid_direction_conflict\":"<<(directionConflict?"true":"false")
         <<",\"laser_planes\":";planes.json(s);
        s<<"}";return s.str();
    }
};
} // namespace plate
