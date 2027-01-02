// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "guide.hpp"
#include "navigation.hpp"
#include "front.hpp"

// UI thread only. Camera controls affect this renderer, never tracking.
struct Dashboard {
    View3D camera;
    optional<View3D> lastVisible;
    V pivot{0,0,300};
    Pose pose;
    bool centered=false,registered=false,manual=false;
    cv::Mat scene;
    FrontLayer front;
    int hiddenRear=0;
    RECT cloud{},image{},meter{},fit{},record{},stop{};
    int w=0,h=0;
    float dpi=1;
    HFONT body{},title{},small{};
    COLORREF bg=RGB(10,10,12),panel=RGB(20,20,23),fg=RGB(237,244,250),
             quiet=RGB(166,167,174),accent=RGB(106,172,255),amber=RGB(251,199,104),
             red=RGB(255,120,120),blue=RGB(78,168,255),hair=RGB(55,68,81);
    int u(int n)const{return int(round(n*dpi));}
    static int width(RECT r){return int(r.right-r.left);}
    static int height(RECT r){return int(r.bottom-r.top);}
    static void fill(HDC dc,RECT r,COLORREF c){
        if(width(r)<=0||height(r)<=0)return;
        SetDCBrushColor(dc,c);FillRect(dc,&r,(HBRUSH)GetStockObject(DC_BRUSH));
    }
    void line(HDC dc,RECT r,const string& text,HFONT font,COLORREF color,int flags=DT_LEFT){
        if(width(r)<=0||height(r)<=0)return;
        SetBkMode(dc,TRANSPARENT);SetTextColor(dc,color);
        auto old=SelectObject(dc,font);
        DrawTextA(dc,text.c_str(),-1,&r,flags|DT_SINGLELINE|DT_VCENTER|DT_END_ELLIPSIS|DT_NOPREFIX);
        SelectObject(dc,old);
    }
    void dot(HDC dc,int x,int y,COLORREF c,int d=5)const{
        int r=max(2,u(d));
        SetDCBrushColor(dc,c);auto br=SelectObject(dc,GetStockObject(DC_BRUSH));
        auto pen=SelectObject(dc,GetStockObject(NULL_PEN));
        Ellipse(dc,x-r,y-r,x+r+1,y+r+1);
        SelectObject(dc,pen);SelectObject(dc,br);
    }
    void layout(int width,int height,float factor,HFONT text,HFONT heading,HFONT sub){
        w=width;h=height;dpi=factor;body=text;title=heading;small=sub;
        int gap=u(10),top=u(62),bottom=h-u(10);
        int right=w-gap;
        int strip=max(u(302),min({int(w*.275),int((h-u(383))*1.25),u(430)}));
        int x=right-strip;
        cloud={0,top,x-gap,bottom};
        int photo=clamp(int(.8*(strip-u(24))),u(140),max(u(140),h-u(397)));
        image={x,top,right,top+u(78)+photo};
        meter={x,image.bottom+u(14),right,bottom};
        stop={right-u(142),u(11),right,u(49)};
        record={stop.left-u(116),u(11),stop.left-u(10),u(49)};
        fit={record.left-u(144),u(11),record.left-u(10),u(49)};
    }
    void reset(){
        camera=View3D{};lastVisible.reset();centered=false;manual=false;registered=false;
        pose={};pivot=V(0,0,300);
    }
    static string timeText(int seconds){
        return to_string(seconds/60)+":"+(seconds%60<10?"0":"")+to_string(seconds%60);
    }
    // A consistent projection is more important than fitting a growing
    // silhouette to the pane. The optical zoom stays fixed as points arrive.
    void project(const guide::View& frame){
        if((frame.stats.frames>0)!=registered)lastVisible.reset();
        projectLive(frame);
        if(frame.dots.empty())return;
        // Guard the operator's inspection controls only. If the real
        // scanner moves, keep projecting the latest measured pose.
        if(!front.drawn&&lastVisible){
            auto& old=*lastVisible;
            if(old.zoom!=camera.zoom||old.panX!=camera.panX||old.panY!=camera.panY||
               cv::norm(camera.R-old.R)>1.e-8){
                camera=old;
                projectLive(frame);
            }
        }
        if(front.drawn)lastVisible=camera;
    }
    void projectLive(const guide::View& frame){
        int nx=width(cloud),ny=height(cloud);
        if(nx<=0||ny<=0)return;
        scene.create(ny,nx,CV_8UC4);scene.setTo(cv::Scalar(15,14,14,255));
        int pitch=max(16,u(32));
        for(int y=pitch/2;y<ny;y+=pitch)for(int x=pitch/2;x<nx;x+=pitch)
            scene.at<cv::Vec4b>(y,x)={44,43,43,255};
        auto &s=frame.stats;
        bool tracked=s.frames>0;
        if(!manual||!centered||tracked!=registered){
            pose=s.pose();
            double z=s.range.usable()?s.range.mm:300.;
            pivot=V(640-s.cx,512-s.cy,s.fx)*(z/s.fx);
        }
        registered=tracked;
        if(!frame.dots.empty())centered=true;
        // Invert camera-to-map registration, then apply any user orbit in
        // the current camera frame. Manual inspection freezes that frame.
        M rot=camera.R*pose.R.t();
        V translation=pivot-camera.R*pivot-rot*pose.t;
        P eye=P(-rot.t()*translation);
        auto A=cv::Matx33f(rot);P b=P(translation);
        int sy=max(1,ny-u(98));
        double k=min(nx/1280.,sy/1024.)*camera.zoom;
        V offset=camera.offset(nx,ny);
        double left=offset[0]+(s.cx-640)*k,top=offset[1]-u(15)+(s.cy-512)*k;
        double f=k*s.fx;
        const double spacing=tracked?Coverage::spacing:.35;
        front.begin(nx,ny,f/max(120.,pivot[2]),spacing);
        int rear=0;
        for(const auto& v:frame.dots){
            // Older shared previews also carry first sightings and a
            // second copy of the current laser line. Ignore both.
            cv::Vec4b col(v.b,v.g,v.r,255);
            if(tracked&&(v.live||(col!=Coverage::confirmed&&col!=Coverage::tentative)))continue;
            P p(v.x,v.y,v.z);
            P t=A*p+b;
            if(!(t[2]>30&&t[2]<1700))continue;
            double scale=f/t[2];
            float x=float(left+t[0]*scale),y=float(top+t[1]*scale);
            if(x<0||x>=nx||y<0||y>=ny)continue;
            // A ray from the opposite side is unreliable evidence for a
            // visible face. Keep near-tangent observations.
            if(!manual&&!v.live){
                P ray(float(v.dx),float(v.dy),float(v.dz));
                P dir=eye-p;
                if(ray.dot(dir)<-19.f*sqrt(dir.dot(dir))){rear++;continue;}
            }
            auto ink=!tracked?FrontLayer::Preview:col==Coverage::confirmed?FrontLayer::Blue:FrontLayer::Gold;
            if(tracked&&v.support>0)col=Coverage::gradient((v.support-1)*.01f);
            front.add(x,y,t[2],col,float(scale*spacing),ink);
        }
        hiddenRear=rear;
        front.paint(scene,{15,14,14,255});
    }
    static void blit(HDC dc,RECT r,const cv::Mat& img){
        if(img.empty()||width(r)<=0||height(r)<=0)return;
        BITMAPINFO bi{};auto &b=bi.bmiHeader;b.biSize=sizeof(b);b.biWidth=img.cols;b.biHeight=-img.rows;
        b.biPlanes=1;b.biBitCount=32;
        double s=min(width(r)/double(img.cols),height(r)/double(img.rows));
        int a=cvRound(img.cols*s),d=cvRound(img.rows*s);
        int old=SetStretchBltMode(dc,s<1.?HALFTONE:COLORONCOLOR);
        if(s<1)SetBrushOrgEx(dc,0,0,nullptr);
        StretchDIBits(dc,r.left+(width(r)-a)/2,r.top+(height(r)-d)/2,a,d,0,0,img.cols,img.rows,
            img.data,&bi,DIB_RGB_COLORS,SRCCOPY);
        SetStretchBltMode(dc,old);
    }
    void distance(HDC dc,guide::Range r){
        using guide::Range;
        fill(dc,meter,panel);
        int x=meter.left+u(15),end=meter.right-u(15),y=meter.top;
        auto col=!r.valid()?quiet:!r.usable()?amber:
            r.mm<=r.nearMM||r.mm>=r.farMM?red:r.shift()?amber:accent;
        string source=r.source==Range::Part?"Part":r.source==Range::Center?"Center":
            r.source==Range::Surface?"Surface":r.source==Range::Plate?"Plate only":"No signal";
        line(dc,{x,y+u(6),end,y+u(34)},"Distance",body,fg);
        line(dc,{x,y+u(6),end,y+u(34)},source,small,quiet,DT_RIGHT);
        line(dc,{x,y+u(33),x+u(120),y+u(73)},r.valid()?to_string(r.mm)+" mm":"-- mm",title,fg);
        line(dc,{x+u(99),y+u(33),end,y+u(73)},r.instruction(),body,col,DT_RIGHT);
        int top=y+u(81),bar=meter.bottom-u(74),bottom=bar+u(9);
        int left=x+u(6),right=end-u(6);
        auto pos=[&](int z){
            return left+int((right-left)*(clamp(z,Range::first,Range::last)-Range::first)/double(Range::last-Range::first));
        };
        int a=pos(r.low),b=pos(r.high);
        fill(dc,{a,top,b,bar},RGB(25,66,64));
        fill(dc,{left,bar,right,bottom},RGB(104,62,69));
        fill(dc,{pos(r.nearMM),bar,pos(r.farMM),bottom},RGB(156,125,72));
        fill(dc,{a,bar,b,bottom},accent);
        int peak=max(1,*max_element(r.hist.begin(),r.hist.end()));
        for(int i=0;i<Range::bins;i++)if(r.hist[i]){
            int z=Range::first+Range::step*i;
            int high=int((bar-top-u(7))*sqrt(double(r.hist[i])/peak));
            fill(dc,{pos(z),bar-u(3)-high,pos(z+Range::step)-1,bar-u(3)},
                 z>=r.low&&z<r.high?RGB(66,172,149):RGB(124,149,171));
        }
        if(r.valid()){
            int xp=pos(r.mm);
            fill(dc,{xp-u(1),top-u(3),xp+u(2),bottom+u(2)},fg);
            dot(dc,xp,bar+u(4),bg,7);dot(dc,xp,bar+u(4),fg,5);
        }
        line(dc,{x,bottom+u(2),end,bottom+u(29)},"Closer",small,quiet);
        line(dc,{x,bottom+u(2),end,bottom+u(29)},"Farther",small,quiet,DT_RIGHT);
        line(dc,{x,meter.bottom-u(36),end,meter.bottom-u(6)},
             "Target   "+to_string(r.low)+" - "+to_string(r.high)+" mm",body,accent,DT_CENTER);
    }
    void paint(HDC dc,const cv::Mat& photo,const guide::View& frame,bool watching,
               bool recording,bool stopping,bool drawButtons=false,bool replay=false){
        using guide::Stats;
        auto& s=frame.stats;
        bool stale=s.stale()&&!replay;
        bool waiting=!s.tick||photo.empty();
        bool lost=s.phase==Stats::Lost;
        bool paused=!recording&&s.frames>0;
        bool active=recording&&!waiting&&!lost&&!stale&&!stopping;
        auto state=stopping?"Finishing":waiting?"Connecting":stale?"No update":paused?"Paused":
                   !recording?"Preview":lost?"Tracking lost":"Scanning";
        COLORREF color=stopping||paused?quiet:waiting?quiet:stale||lost?red:accent;
        fill(dc,{0,0,w,h},bg);
        fill(dc,{u(18),u(17),u(22),u(43)},accent);
        line(dc,{u(34),0,u(203),u(60)},SF_NAME,title,fg);
        dot(dc,u(224),u(30),color);
        line(dc,{u(239),0,u(349),u(60)},state,body,color);
        string meta=replay?"Offline replay":watching?"Shared":s.object>=0&&s.object<int(size(objects))?objects[s.object].title:"Laser";
        if(s.autoSurface&&!replay)meta=watching?"Shared / Auto":"Auto surface";
        if(s.temporary)meta="RAM only";
        if(!s.limit&&!s.temporary)meta=s.frames?timeText(s.seconds)+" elapsed":"";
        if(s.limit>0){
            int room=fit.left-u(370);
            if(room<u(200)&&!s.temporary&&!watching)meta=replay&&room>=u(146)?"Replay":"";
            if(room<u(150))meta=s.temporary?"RAM":watching?"Shared":"";
            meta+=(meta.empty()?"":"   /   ")+timeText(max(0,s.limit-s.seconds))+" left";
        }
        line(dc,{u(354),0,fit.left-u(10),u(60)},meta,small,s.temporary?amber:quiet);
        if(drawButtons){
            for(auto r:{fit,record,stop})fill(dc,r,r.left==record.left?accent:RGB(53,66,81));
            line(dc,fit,manual?"Follow scanner":"Reset view",body,fg,DT_CENTER);
            line(dc,record,recording?"Pause":paused?"Resume":"Scan",body,bg,DT_CENTER);
            line(dc,stop,s.temporary?"Stop and review":"Stop and save",body,fg,DT_CENTER);
        }
        project(frame);
        blit(dc,cloud,scene);
        int left=cloud.left+u(15),end=cloud.right-u(15),top=cloud.top,bot=cloud.bottom;
        fill(dc,{cloud.left,top,cloud.right,top+u(34)},panel);
        line(dc,{left,top,end,top+u(34)},s.frames?(manual?"3D  /  Inspect":"3D  /  Following scanner"):"3D  /  Live points",body,fg);
        string counts=s.frames?"Support  "+to_string(s.support)+" / 100":"Live preview";
        if(s.limited)counts="Map full   /   "+counts;
        line(dc,{left+u(120),top,end,top+u(34)},counts,body,s.limited?amber:quiet,DT_RIGHT);
        fill(dc,{cloud.left,bot-u(64),cloud.right,bot},panel);
        if(s.frames&&s.seen&&s.red==s.seen&&!lost&&!waiting){
            int y=(top+bot)/2-u(19);
            line(dc,{left,y-u(26),end,y+u(13)},"Building coverage",title,fg,DT_CENTER);
            line(dc,{left,y+u(17),end,y+u(51)},"Points appear when a surface is seen again.",body,quiet,DT_CENTER);
        }else if(frame.dots.empty()||(!s.seen&&s.frames)){
            int y=(top+bot)/2-u(19);
            line(dc,{left,y-u(26),end,y+u(13)},waiting?"Connecting to scanner":lost?"Find the markers":"Waiting for points",title,fg,DT_CENTER);
            line(dc,{left,y+u(17),end,y+u(51)},waiting?"The camera and 3D view will appear together.":
                lost?"Keep five or more markers in view.":"Aim the laser lines at the part.",body,quiet,DT_CENTER);
        }else if(!front.drawn){
            int y=(top+bot)/2-u(19);
            line(dc,{left,y-u(26),end,y+u(13)},"No points in view",title,fg,DT_CENTER);
            line(dc,{left,y+u(17),end,y+u(51)},manual?"Press F to follow the scanner.":
                "Press F to reset zoom or return to the part.",body,quiet,DT_CENTER);
        }
        int cy=bot-u(46);
        auto legend=[&](int x,COLORREF c,string name,int dx,int radius){
            dot(dc,x+u(5),cy,c,radius);
            line(dc,{x+u(17),cy-u(15),x+u(dx),cy+u(15)},name,small,fg);
        };
        if(s.frames){
            line(dc,{left,cy-u(15),left+u(50),cy+u(15)},"Weak",small,fg);
            for(int i=0;i<96;i++){
                auto c=Coverage::gradient(i/95.f);
                fill(dc,{left+u(51+i),cy-u(4),left+u(52+i),cy+u(4)},RGB(c[2],c[1],c[0]));
            }
            line(dc,{left+u(157),cy-u(15),left+u(235),cy+u(15)},"Strong",small,fg);
        }else legend(left,RGB(151,250,209),"Live points",118,4);
        auto& sweep=s.sweep;
        bool repeatHeight=sweep.count==Coverage::Sweep::sectors;
        if(s.frames&&sweep.frames){
            int x=left+u(244),room=end-x;
            int label=u(repeatHeight?109:84);
            if(room>=label+u(72)){
                int pitch=min(u(9),(room-label)/Coverage::Sweep::sectors);
                x=end-Coverage::Sweep::sectors*pitch-label;
                for(int i=0;i<Coverage::Sweep::sectors;i++,x+=pitch){
                    bool seen=(repeatHeight?sweep.secondMask:sweep.mask)&(1u<<i),here=active&&i==sweep.current;
                    int length=u(here?10:6);
                    fill(dc,{x,cy-length,x+pitch-max(1,u(1)),cy+length},here?fg:seen?accent:hair);
                }
            }
            string views=repeatHeight?"2 heights "+to_string(sweep.secondCount):"Views "+to_string(sweep.count);
            line(dc,{x,cy-u(16),end,cy+u(15)},views+"/24",small,fg,DT_RIGHT);
        }
        string tip;
        auto tipColor=quiet;
        if(stopping)tip="Refining the scan. Keep this window open.";
        else if(waiting)tip="Keep the part and its markers together.";
        else if(stale){tip="Waiting for a camera frame. Last view held.";tipColor=amber;}
        else if(s.capacityPct<=10&&s.frames&&!lost){
            tip=to_string(s.capacityPct)+"% capacity left. Finish this pass and combine another scan.";
            tipColor=amber;
        }
        else if(paused)tip="Coverage paused. The camera and distance gauge are live.";
        else if(s.visible<5||lost){
            tip=lost&&s.visible>=5?"Tracking lost. Return to a previously scanned area.":
                 "Keep at least five markers in view.";
            tipColor=amber;
        }else if(s.temporary){tip="RAM only. Keep this window open to review the scan.";tipColor=amber;}
        else if(!recording)tip="Select Scan to start building coverage.";
        else if(s.limited){tip="Coverage map full. Finish this pass and start another.";tipColor=amber;}
        else if(!manual&&s.lowGain)tip="Little new support. Change angle or finish this pass.";
        else if(!manual&&sweep.frames>=12&&sweep.count<24)
            tip=end-left>=u(499)?"Teal marks viewing directions. Revisit the dark gaps.":
                "Keep moving around the part to see more angles.";
        else if(!manual&&repeatHeight)tip=sweep.secondCount<Coverage::Sweep::sectors?
            "Full turn. Try 12 degrees higher or lower for the next pass.":
            "Two heights seen. Check for gaps and inspect the underside.";
        else tip=manual?"Inspecting. Select Follow scanner to return to the live angle.":"Left drag to rotate   /   Right or middle drag to pan   /   Wheel to zoom";
        if(!manual&&active&&sweep.elevation>=0&&end-left>=u(670))
            tip+="   /   "+to_string(sweep.elevation)+" degrees above plate";
        line(dc,{left,bot-u(33),end,bot-u(2)},tip,small,tipColor);
        fill(dc,image,panel);
        int x=image.left+u(13),right=image.right-u(13),y=image.top;
        line(dc,{x,y,right,y+u(40)},"Laser camera",body,fg);
        line(dc,{x,y,right,y+u(40)},waiting?"":stale?"Last frame":to_string(s.fps)+" fps",small,quiet,DT_RIGHT);
        RECT r={x,y+u(40),right,image.bottom-u(38)};
        fill(dc,r,RGB(12,17,23));blit(dc,r,photo);
        if(!waiting){
            line(dc,{x,r.bottom,right,image.bottom},to_string(s.visible)+" markers",small,s.visible<5?amber:fg);
            line(dc,{x,r.bottom,right,image.bottom},to_string(s.lines)+" lines",small,fg,DT_RIGHT);
            if(active)line(dc,{x,r.bottom,right,image.bottom},to_string(s.matched)+" matched",small,quiet,DT_CENTER);
        }
        guide::Range distanceNow=s.range;
        if(stale||stopping){
            distanceNow={};
            distanceNow.limits(s.range.nearMM,s.range.farMM);
        }
        distance(dc,distanceNow);
    }
};
