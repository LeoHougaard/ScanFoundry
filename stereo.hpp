// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "native.hpp"
#include <future>
#include "profile.hpp"
#include "marker.hpp"
#include "stripe.hpp"
#include "faint.hpp"

struct Sample {
    Cloud xyz; Points markers; vector<cv::Point> pixels, circles;
    // Only for guidance. Never store out-of-depth returns as scan points.
    Cloud outside;
    int lines=0;
    vector<int> stripe;
    // Optional same-detection pairs, emitted only by offline marker replay.
    vector<cv::Vec<double,8>> targetPairs;
    Points apparent;
    vector<double> measuredDiameters;
    int correctedTargets=0,recovered=0,sensitive=0;
    cv::Mat preview;
};
struct Stereo {
    static constexpr int W=1280,H=1024;
    cv::Mat map1,map2,image,raw,blurred;
    double fx,cx,cy,invBase,offset;
    float c[11][5][6];
    tjhandle decoder=tjInitDecompress();
    double jpegTime=0,rectTime=0,detectTime=0,stripeTime=0;
    int processed=0;
    bool concurrent=true;
    bool metal=false;
    bool calibrating=false;
    bool compareTargets=false;
    bool preciseStripes=true,faintReturns=false,autoSurface=false;
    // Row-local ownership in each eye. A less certain pass can only add
    // a new binocular observation. Never move or count a strong one twice.
    cv::Mat occupied;
    bool claim(int y,float l,float r,bool primary){
        auto a=occupied.ptr<uchar>(y),b=occupied.ptr<uchar>(y+H);
        int x=cvRound(l),z=cvRound(r);
        if(x<4||z<4||x>=W-4||z>=W-4)return false;
        if(!primary&&(a[x]||b[z]))return false;
        memset(a+x-4,1,9);memset(b+z-4,1,9);
        return true;
    }
    Correction profile;
    Stereo(const fs::path& dir) {
        if(!decoder)throw runtime_error("JPEG startup failed");
        cv::FileStorage db((dir/"calibration.json").string(),cv::FileStorage::READ);
        if(!db.isOpened())throw runtime_error("Missing calibration.json");
        auto Q=db["Q"];
        cx=-double(Q[0][3]);cy=-double(Q[1][3]);fx=double(Q[2][3]);
        invBase=double(Q[3][2]);offset=double(Q[3][3]);
        if(abs(fx-1622)>.5 || invBase<.008 || invBase>.011)throw runtime_error("Check camera calibration");
        for(int i=0;i<11;i++)for(int j=0;j<5;j++)for(int k=0;k<6;k++)
            c[i][j][k]=float(db["lines"][i][j][k+2]);
        cv::Mat maps(H*2,W,CV_32FC2);
        for(int side=0;side<2;side++){
            vector<double> d;db[side?"R":"L"]>>d;
            if(d.size()!=25)throw runtime_error("Invalid lens calibration");
            M m(d.data()+16);
            for(int y=0;y<H;y++)for(int x=0;x<W;x++){
                V ray=m*V(x,y,1);
                double u=ray[0]/ray[2],v=ray[1]/ray[2],q=u*u+v*v;
                double k=1+q*(d[4]+q*(d[5]+q*d[8]));
                double a=d[0]+d[2]*(u*k+2*d[6]*u*v+d[7]*(q+2*u*u));
                double b=d[1]+d[3]*(v*k+2*d[7]*u*v+d[6]*(q+2*v*v));
                maps.at<cv::Vec2f>(y+side*H,x)=(b<0||b>=H-1)?cv::Vec2f(-1,-1):cv::Vec2f(float(a),float(b+side*H));
            }
        }
        cv::convertMaps(maps,cv::noArray(),map1,map2,CV_16SC2);
        raw.create(H*2,W,CV_8U);
    }
    ~Stereo(){tjDestroy(decoder);}
    V xyz(double l,double r,double y,int stripe=-1)const{
        double z=profile.scale*fx/((l-r+(stripe<0?0:profile.bias[stripe]))*invBase+offset);
        return {(l-cx)*z/fx,(y-cy)*z/fx,z};
    }
    vector<V> dots(const cv::Mat& a,vector<cv::RotatedRect>& ellipses){
        cv::Mat binary;
        cv::threshold(a,binary,29,255,cv::THRESH_BINARY);
        cv::morphologyEx(binary,binary,cv::MORPH_OPEN,cv::getStructuringElement(cv::MORPH_ELLIPSE,{9,5}));
        vector<vector<cv::Point>> contours;
        cv::findContours(binary,contours,cv::RETR_EXTERNAL,cv::CHAIN_APPROX_NONE);
        vector<V> out;
        for(auto& contour:contours){
            if(contour.size()<28 || contour.size()>230)continue;
            double area=cv::contourArea(contour);
            if(area<100 || area>2400)continue;
            auto fit=cv::fitEllipse(contour);
            double h=fit.size.height,w=fit.size.width,fill=area/(.7854*h*w);
            if(h>14 && h<58 && w/h>.29 && fill>.73 && fill<1.20 && fit.center.y>.36*h && fit.center.y<H-.36*h){
                out.emplace_back(fit.center.x,fit.center.y,h);
                ellipses.push_back(fit);
            }
        }
        return out;
    }
    void targets(Sample& out){
        auto left=image.rowRange(0,H),right=image.rowRange(H,H*2);
        vector<cv::RotatedRect> leftSeed,rightSeed;
        auto L=dots(left,leftSeed),R=dots(right,rightSeed);
        vector<pair<int,int>> links;vector<int> counts(L.size()),rc(R.size());
        for(int i=0;i<int(L.size());i++)for(int j=0;j<int(R.size());j++){
            V a=L[i],b=R[j];
            if(abs(a[1]-b[1])>1.5 || abs(a[2]-b[2])>6)continue;
            V p=xyz(a[0],b[0],a[1]);
            double diam=(a[2]+b[2])*.5*p[2]/fx;
            if(p[2]<195 || p[2]>405 || diam<4.8 || diam>7.4)continue;
            links.emplace_back(i,j);counts[i]++;rc[j]++;
        }
        vector<cv::Vec2d> areas;
        for(auto [i,j]:links)if(counts[i]==1 && rc[j]==1){
            V a=L[i],b=R[j];
            V l=a,r=b;
            // A one-eyed refinement can create a false change in disparity
            // near a clipped sticker. Always use a matched pair of fits.
            cv::Vec2d area{};
            bool refined=target::refine(left,leftSeed[i],l,&area[0])&&target::refine(right,rightSeed[j],r,&area[1]);
            // Use the same left ray as the laser samples. Residual vertical
            // disparity is a match diagnostic, not a second left-image row.
            V point=xyz(l[0],r[0],l[1]);
            if(!refined||point[2]<195||point[2]>405||abs(l[1]-r[1])>1.5){
                l=a;r=b;point=xyz(a[0],b[0],a[1]);
                area={0.,0.};
            }
            out.markers.push_back(point);
            areas.push_back(area);
            if(compareTargets){
                V before=xyz(a[0],b[0],(a[1]+b[1])*.5);
                out.targetPairs.push_back({before[0],before[1],before[2],point[0],point[1],point[2],
                                           b[1]-a[1],r[1]-l[1]});
            }
            out.circles.emplace_back(int(a[0]*.5),int(a[1]*.5));
        }
        if(compareTargets)out.apparent=out.markers;
        // Do not infer an orientation for stickers on unrelated faces.
        if(out.markers.size()<5||out.markers.size()>24)return;
        Tracker plate;plate.seed(out.markers);
        if(!plate.flat)return;
        for(size_t i=0;i<out.markers.size();i++){
            auto& p=out.markers[i];
            if(abs(plate.normal.dot(p-plate.center))>.55)continue;
            double d=target::diameter(p,plate.normal,areas[i][0],areas[i][1],fx,profile.scale/invBase);
            if(compareTargets&&d>0)out.measuredDiameters.push_back(d);
            if(!(d>=5.35&&d<=6.65))continue;
            p=target::circleCenter(p,plate.normal,3.);
            out.correctedTargets++;
            if(compareTargets)for(int j=0;j<3;j++)out.targetPairs[i][3+j]=p[j];
        }
    }
    template<bool sensitive>
    int peaks(const unsigned char* p,float *xs,int *columns){
        int n=0;
        for(int x=7;x<W-7 && n<64;x++){
            int v=p[x];
            if(v<(sensitive?19:36)||v<=p[x-1]||v<p[x+1])continue;
            float base=max(sensitive?16.f:19.f,(p[x-6]+p[x+6])*.5f);
            if(sensitive){
                if(v-base<2.5f || max(p[x-6],p[x+6])>v-2)continue;
            }else if(v-base<12 || max(p[x-6],p[x+6])>v*.72f)continue;
            float sum=0,dx=0;
            for(int j=-5;j<=5;j++){float w=max(0.f,p[x+j]-base);sum+=w;dx+=j*w;}
            if(sum>(sensitive?8:32) && abs(dx)<(sensitive?1.8f:1.6f)*sum){
                columns[n]=x;xs[n++]=x+dx/sum;
            }
        }
        return n;
    }
    bool matches(float l,float r,int y,int id)const{
        auto p=c[id][(5*y)/H];
        float pred=((p[0]*l+p[1]*y)+p[3])*l+(p[2]*y+p[4])*y+p[5]-1.3f;
        return abs(pred-r)<1.35f;
    }
    // A repeatable match needs a single line and a unique peak in both eyes.
    template<typename Visit>
    void pairs(int y,const float* a,int na,const float* b,int nb,Visit visit)const{
        int left[64]={},right[64]={},which[64],stripe[64];
        for(int i=0;i<na;i++){
            float x=a[i];
            for(int k=0;k<11;k++){
                auto p=c[k][(5*y)/H];
                float pred=((p[0]*x+p[1]*y)+p[3])*x+(p[2]*y+p[4])*y+p[5]-1.3f;
                if(x-pred< -145 || x-pred>295)continue;
                for(int j=0;j<nb;j++)if(abs(pred-b[j])<1.35f){
                    left[i]++;right[j]++;which[i]=j;stripe[i]=k;
                }
            }
        }
        for(int i=0;i<na;i++)
            if(left[i]==1&&right[which[i]]==1)visit(i,which[i],stripe[i]);
    }
    using Traces=array<vector<stripe::Hit>,11>;
    void recover(Sample& out,int nearMM,int farMM,cv::Rect roi,
                 const Traces& original,array<int,11>& counts){
        using stripe::Faint;
        static_assert(W==Faint::W);
        array<vector<Faint::Hit>,11> traces;
        for(int y=5;y<H-5;y++){
            float a[64],b[64],sa[64],sb[64];
            int na=Faint::peaks(image,y,a,sa);
            if(!na||na>52)continue;
            int nb=Faint::peaks(image,y+H,b,sb);
            if(!nb||nb>52)continue;
            pairs(y,a,na,b,nb,[&](int i,int j,int id){
                traces[id].push_back({a[i],b[j],y,sa[i],sb[j]});
            });
        }
        for(int id=0;id<11;id++){
            auto& line=traces[id];auto& strong=original[id];int cursor=0;
            for(int j=0;j<int(line.size());j++){
                auto& h=line[j];
                while(cursor<int(strong.size())&&strong[cursor].y<h.y)cursor++;
                bool used=false;
                for(int k=cursor;k<int(strong.size())&&strong[k].y==h.y;k++){
                    if(strong[k].support>=2&&(abs(strong[k].l-h.l)<4||abs(strong[k].r-h.r)<4)){
                        used=true;break;
                    }
                }
                float l,r;
                if(used||!Faint::refine(line,j,l,r)||!matches(l,r,h.y,id))continue;
                cv::Point xy(int(l/2),h.y/2);
                if(!roi.contains(xy))continue;
                V p=xyz(l,r,h.y,id);
                if(p[2]<nearMM||p[2]>farMM)continue;
                if(autoSurface){
                    if(!claim(h.y,l,r,false))continue;
                    counts[id]++;
                }
                if(calibrating)out.stripe.push_back(id);
                out.xyz.emplace_back(p);out.pixels.push_back(xy);out.recovered++;
            }
        }
    }
    template<bool sensitive>
    void extract(Sample& out,int nearMM,int farMM,cv::Rect roi,bool guiding,
                 Traces& hits,array<int,11>& counts){
        using stripe::Hit;
        for(int y=5;y<H-5;y++){
            float a[64],b[64];int lcol[64],rcol[64];
            int na=peaks<sensitive>(blurred.ptr(y),a,lcol);
            int nb=peaks<sensitive>(blurred.ptr(y+H),b,rcol);
            if(!na || !nb || na>40 || nb>40)continue;
            pairs(y,a,na,b,nb,[&](int i,int j,int id){
                float l=a[i],r=b[j];
                auto &line=hits[id];
                Hit h{l,r,y,lcol[i],rcol[j]};
                for(auto it=line.rbegin();it!=line.rend() && y-it->y<=4;it++){
                    if(it->y!=y && abs(it->l-l)<6 && abs(it->r-r)<6 && (!sensitive||abs((it->l-it->r)-(l-r))<3)){
                        it->support++;h.support++;
                    }
                }
                line.push_back(h);
            });
        }
        for(auto& line:hits){
            int id=int(&line-hits.data()),minimum=sensitive?2:1;
            for(auto& h:line)if(h.support>=minimum){
                h.x1=h.l;h.x2=h.r;
                if(preciseStripes&&sensitive){
                    float l=stripe::centre(image,h.leftPeak,h.y,h.l);
                    float r=stripe::centre(image,h.rightPeak,h.y+H,h.r);
                    if(matches(l,r,h.y,id)){h.x1=l;h.x2=r;}
                }
            }
            for(int k=0;k<int(line.size());k++){
                auto& h=line[k];
                if(h.support<minimum)continue;
                cv::Point xy(int(h.l/2),h.y/2);
                if(!roi.contains(xy))continue;
                if(autoSurface&&sensitive&&(occupied.ptr<uchar>(h.y)[cvRound(h.l)]||
                    occupied.ptr<uchar>(h.y+H)[cvRound(h.r)]))continue;
                V seed=xyz(h.l,h.r,h.y,id);
                if(seed[2]<nearMM||seed[2]>farMM){
                    if(guiding)out.outside.emplace_back(seed);
                    continue;
                }
                cv::Vec2f pair(h.x1,h.x2);
                if(preciseStripes){
                    auto q=stripe::transition(line,k,minimum)?
                        cv::Vec2f(stripe::singleRow(image,h.leftPeak,h.y,h.x1),
                                  stripe::singleRow(image,h.rightPeak,h.y+H,h.x2)):
                        stripe::local(line,k,minimum);
                    if(matches(q[0],q[1],h.y,id))pair=q;
                }
                V p=xyz(pair[0],pair[1],h.y,id);
                if(p[2]<nearMM || p[2]>farMM)p=seed;
                if(autoSurface){
                    if(!claim(h.y,h.l,h.r,!sensitive))continue;
                    out.sensitive+=sensitive;
                }
                if(calibrating)out.stripe.push_back(id);
                out.xyz.push_back(P(p));out.pixels.push_back(xy);counts[id]++;
            }
        }
    }
    void stripes(Sample& out,int nearMM,int farMM,cv::Rect roi,bool guiding=false){
        cv::GaussianBlur(image,blurred,{5,5},1);
        Traces hits;
        array<int,11> counts{};
        if(autoSurface){
            occupied.create(2*H,W,CV_8U);
            occupied.setTo(0);
        }
        if(!metal||autoSurface)extract<false>(out,nearMM,farMM,roi,guiding,hits,counts);
        if(metal||autoSurface){
            // Keep the original match problem intact for each threshold.
            // Weak clutter in one region cannot invalidate a bright pair.
            if(autoSurface)for(auto& line:hits)line.clear();
            extract<true>(out,nearMM,farMM,roi,guiding,hits,counts);
            if(preciseStripes&&(autoSurface||faintReturns))recover(out,nearMM,farMM,roi,hits,counts);
        }
        for(int n:counts)out.lines+=n>=5;
    }
    Sample process(vector<unsigned char>& buf,bool show,int nearMM=200,int farMM=400,cv::Rect roi={0,0,640,512}){
        double t=nowSec();
        int w=0,h=0,sub=0;
        if(tjDecompressHeader2(decoder,buf.data(),(unsigned long)buf.size(),&w,&h,&sub)!=0 || w!=W || h!=2*H)
            throw runtime_error("Unexpected stereo JPEG dimensions");
        if(tjDecompress2(decoder,buf.data(),(unsigned long)buf.size(),raw.data,W,W,H*2,TJPF_GRAY,TJFLAG_FASTDCT)!=0)
            throw runtime_error("Failed to decode stereo pair");
        double a=nowSec();
        cv::remap(raw,image,map1,map2,cv::INTER_LINEAR);
        double b=nowSec();
        Sample sample;
        // Each stage reads the rectified image and owns separate Sample members.
        double targetMs=0;
        auto detect=[&](){double t0=nowSec();targets(sample);targetMs=nowSec()-t0;};
        future<void> task;
        if(!calibrating){
            if(concurrent)task=async(launch::async,detect);
            else detect();
        }
        double c=nowSec();
        stripes(sample,nearMM,farMM,roi,show&&!calibrating);
        double d=nowSec();
        if(task.valid())task.get();
        jpegTime+=a-t;rectTime+=b-a;detectTime+=targetMs;stripeTime+=d-c;processed++;
        if(show){
            cv::Mat half;
            cv::resize(image.rowRange(0,H),half,{640,512},0,0,cv::INTER_AREA);
            half.convertTo(half,CV_8U,2.6,-24);
            cv::cvtColor(half,sample.preview,cv::COLOR_GRAY2BGRA);
            for(auto pt:sample.pixels)sample.preview.at<cv::Vec4b>(pt)={180,255,55,255};
            for(auto pt:sample.circles)cv::circle(sample.preview,pt,10,{60,185,255,255},1,cv::LINE_AA);
        }
        return sample;
    }
};
