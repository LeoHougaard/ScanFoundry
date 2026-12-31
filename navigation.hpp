// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
// Screen-space object navigation, shared by clouds, triangle rendering and picking.
struct View3D {
    M R=M::eye();
    V pivot{};
    double zoom=1,panX=0,panY=0;
    // Frame a surface in all three dimensions. A distant stray return
    // should not move the orbit axis away from the part.
    void frame(const Cloud& p,const vector<unsigned char>* mask=nullptr){
        vector<float> x[3];
        auto stride=max<size_t>(1,p.size()/100000);
        for(size_t i=0;i<p.size();i+=stride){
            if(mask&&!(*mask)[i])continue;
            for(int j=0;j<3;j++)x[j].push_back(p[i][j]);
        }
        if(x[0].empty())return;
        const auto count=x[0].size(),trim=count/250;
        auto value=[](vector<float>& a,size_t k){
            nth_element(a.begin(),a.begin()+k,a.end());return double(a[k]);
        };
        for(int j=0;j<3;j++){
            double lo=value(x[j],trim),hi=value(x[j],count-1-trim);
            pivot[j]=.5*(lo+hi);
        }
        x[0].clear();
        for(size_t i=0;i<p.size();i+=stride){
            if(mask&&!(*mask)[i])continue;
            V d=V(p[i])-pivot;x[0].push_back(float(d.dot(d)));
        }
        double radius=sqrt(value(x[0],count-1-trim));
        // Leave a margin through a full rotation, including on a 4K display.
        panX=panY=0;zoom=clamp(59./max(1.,radius),.15,18.);
    }
    void orbit(V delta){
        double angle=length(delta);
        if(angle>1e-10)R=rotation(delta*(1/angle),angle)*R;
    }
    // Mouse turntable, in screen coordinates (right, down, into the screen).
    // Start from the plate vertical or the fitted model's up direction. If
    // the puck has rolled the view, keep that roll without a snap on drag.
    V mouseUp{0,-1,0};
    void mouseOrbit(double dx,double dy){
        constexpr double rate=.8*CV_PI/180.;
        double elevation=asin(clamp(-(R*mouseUp)[2],-1.,1.));
        V axis(0,-cos(elevation),-sin(elevation));
        mouseUp=R.t()*axis;
        double tilt=clamp(elevation+dy*rate,-CV_PI*.5,CV_PI*.5)-elevation;
        R=rotation(V(1,0,0),tilt)*rotation(axis,dx*rate)*R;
    }
    void mouseZoom(double steps){
        // Match the centered wheel response in OrcaSlicer. After a pan the
        // screen center and the rotation pivot are different points.
        double before=zoom;
        magnify(1./(1.-.1*clamp(steps,-4.,4.)));
        pan(panX*(zoom/before-1),panY*(zoom/before-1));
    }
    void magnify(double factor){zoom=clamp(zoom*factor,.15,18.);}
    void pan(double x,double y){
        panX=clamp(panX+x,-20.,20.);
        panY=clamp(panY+y,-20.,20.);
    }
    void zoomAt(double factor,int x,int y,int w,int h){
        if(min(w,h)<1)return;
        V before=anchor(w,h);double old=zoom;
        magnify(factor);
        double k=(1-zoom/old)/min(w,h);
        pan((x-before[0])*k,(y-before[1])*k);
    }
    double scale(int w,int h)const{return min(w,h)*zoom/128;}
    V anchor(int w,int h)const{return V(w*.5+min(w,h)*panX,h*.5+min(w,h)*panY,0);}
    V offset(int w,int h)const{return anchor(w,h)-R*pivot*scale(w,h);}
    V unproject(V pixel,int w,int h)const{return R.t()*(pixel-offset(w,h))*(1./scale(w,h));}
    // Change the center of rotation without translating the image. At
    // high magnification the original part center can be far off screen.
    void orbitAbout(V point){
        V d=R*(point-pivot)*(zoom/128.);
        panX+=d[0];panY+=d[1];pivot=point;
    }
};

// 3DxWare's default KMJ profile maps cap pitch (Rx) to a second,
// virtual mouse. WM_MOUSEWHEEL has no device handle. When both devices
// are present, consume wheel deltas from raw input and ignore the legacy
// copy. Leave Windows mouse buttons, movement and other apps alone.
struct WheelInput {
    bool registered=false;
    vector<HANDLE> virtualMice;

    static bool isKmj(const wchar_t* path){
        return StrStrIW(path,L"#3DXKMJ_HIDMINI&")!=nullptr||
               StrStrIW(path,L"#3DXKMJ_HIDMINI#")!=nullptr;
    }
    void identify(HANDLE device){
        wchar_t path[1024]{};UINT n=UINT(size(path)-1);
        if(GetRawInputDeviceInfoW(device,RIDI_DEVICENAME,path,&n)!=UINT(-1)&&isKmj(path))
            virtualMice.push_back(device);
    }
    bool active(bool puck)const{return puck&&registered&&!virtualMice.empty();}
    int rawDelta(bool puck,HANDLE device,const RAWMOUSE& m)const{
        if(!(m.usButtonFlags&RI_MOUSE_WHEEL)||!active(puck)||!device)return 0;
        if(find(virtualMice.begin(),virtualMice.end(),device)!=virtualMice.end())return 0;
        return SHORT(m.usButtonData);
    }
    bool legacy(bool puck,INPUT_MESSAGE_DEVICE_TYPE type)const{
        return !active(puck)||type==IMDT_TOUCHPAD||type==IMDT_TOUCH||type==IMDT_PEN;
    }
};

struct SpaceMouse {
    bool registered=false,connected=false,fit=false,held=false;
    WheelInput wheel;
    bool nativeAxes()const{return registered&&connected;}
    V shift{},spin{},velocity{},angular{};
    double translated=0,rotated=0,last=0;
    double zoom1=0,zoom2=0,zoomRate=0;
    static bool matches(HANDLE device){
        RID_DEVICE_INFO info{};UINT n=info.cbSize=sizeof(info);
        if(GetRawInputDeviceInfoW(device,RIDI_DEVICEINFO,&info,&n)==UINT(-1)||info.dwType!=RIM_TYPEHID)return false;
        auto &h=info.hid;
        return h.usUsagePage==1&&h.usUsage==8&&(h.dwVendorId==0x256f||
            (h.dwVendorId==0x046d&&h.dwProductId>=0xc603&&h.dwProductId<=0xc62f));
    }
    void detect(){
        connected=false;wheel.virtualMice.clear();UINT count=0;
        if(GetRawInputDeviceList(nullptr,&count,sizeof(RAWINPUTDEVICELIST))!=0||!count)return;
        vector<RAWINPUTDEVICELIST> list(count);
        UINT n=GetRawInputDeviceList(list.data(),&count,sizeof(RAWINPUTDEVICELIST));
        if(n==UINT(-1))return;
        for(UINT i=0;i<n;i++){
            auto& d=list[i];
            if(d.dwType==RIM_TYPEHID&&matches(d.hDevice))connected=true;
            if(d.dwType==RIM_TYPEMOUSE)wheel.identify(d.hDevice);
        }
    }
    void init(HWND win){
        RAWINPUTDEVICE device{1,8,RIDEV_DEVNOTIFY,win}; // foreground only
        registered=RegisterRawInputDevices(&device,1,sizeof(device))!=FALSE;
        RAWINPUTDEVICE mouse{1,2,RIDEV_DEVNOTIFY,win};
        wheel.registered=registered&&RegisterRawInputDevices(&mouse,1,sizeof(mouse))!=FALSE;
        detect();
    }
    void stop(){
        shift=spin=velocity=angular=V{};last=translated=rotated=0;fit=false;
        zoom1=zoom2=zoomRate=0;
    }
    // 3Dconnexion split reports (SpaceMouse Pro) and combined 6-axis reports.
    // Report layout cross-checked with PySpaceMouse's devices.toml.
    bool report(const BYTE* data,UINT n,double now){
        if(n<2)return false;
        if(data[0]==3){
            bool down=(data[1]&2)!=0;
            fit|=down&&!held;held=down;return fit;
        }
        if(n<7||(data[0]!=1&&data[0]!=2))return false;
        auto axis=[&](int i){
            int v=int16_t(data[i]|(data[i+1]<<8));
            double a=clamp((abs(v)-10)/340.,0.,1.);
            return copysign(a*(.35+.65*a),double(v));
        };
        auto group=[&](int i){return V(axis(i),axis(i+2),axis(i+4));};
        if(data[0]==1){
            if(now-translated>.08){zoom1=zoom2=zoomRate=0;velocity[1]=0;}
            shift=group(1);translated=now;
            // Ignore an isolated excursion, including one very large
            // sample in an otherwise steady pan. Rotation-only packets
            // must not insert an artificial zero into this filter.
            double z=shift[1];
            shift[1]=clamp(z,min(zoom1,zoom2),max(zoom1,zoom2));
            zoom2=zoom1;zoom1=z;
        }
        if(data[0]==2||n>=13){spin=group(data[0]==2?1:7);rotated=now;}
        return shift.dot(shift)>0||spin.dot(spin)>0||last!=0;
    }
    bool read(HRAWINPUT handle,bool allowMotion,int& wheelDelta){
        wheelDelta=0;
        alignas(RAWINPUT) BYTE buf[4096];UINT size=sizeof(buf);
        UINT n=GetRawInputData(handle,RID_INPUT,buf,&size,sizeof(RAWINPUTHEADER));
        if(n==UINT(-1)||n<sizeof(RAWINPUTHEADER))return false;
        auto &r=*reinterpret_cast<RAWINPUT*>(buf);
        if(r.header.dwType==RIM_TYPEMOUSE){
            if(n>=offsetof(RAWINPUT,data.mouse)+sizeof(RAWMOUSE))
                wheelDelta=wheel.rawDelta(nativeAxes(),r.header.hDevice,r.data.mouse);
            return false;
        }
        if(!allowMotion||n<offsetof(RAWINPUT,data.hid.bRawData))return false;
        if(r.header.dwType!=RIM_TYPEHID||!matches(r.header.hDevice))return false;
        auto &h=r.data.hid;
        if(!h.dwSizeHid||h.dwCount>(n-offsetof(RAWINPUT,data.hid.bRawData))/h.dwSizeHid)return false;
        connected=true;bool changed=false;
        double now=nowSec();
        for(UINT i=0;i<h.dwCount;i++)changed|=report(h.bRawData+i*h.dwSizeHid,h.dwSizeHid,now);
        return changed;
    }
    bool advance(View3D& view,double now){
        // Filter velocities in seconds, independent of HID packet rate.
        // Drop stale axes separately and never make up a delayed paint in one jump.
        if(now-translated>.08){shift=velocity=V{};zoom1=zoom2=zoomRate=0;}
        if(now-rotated>.08)spin=angular=V{};
        double dt=last?clamp(now-last,0.,.023):.012;
        auto smooth=[dt](V& current,V target){
            double tau=target.dot(target)<current.dot(current)?.022:.046;
            current+=(target-current)*(1-exp(-dt/tau));
            if(!target.dot(target)&&current.dot(current)<.000016)current=V{};
        };
        // Integrate zoom in log space with a bounded change per paint,
        // separately from the other axes. Never repay a dropped frame.
        double zdt=min(.017,dt);
        double ztarget=shift[1];
        double tau=ztarget*zoomRate<=0||abs(ztarget)<abs(zoomRate)?.024:.067;
        zoomRate+=(ztarget-zoomRate)*(1-exp(-zdt/tau));
        if(!ztarget&&abs(zoomRate)<.004)zoomRate=0;
        smooth(velocity,shift);smooth(angular,spin);velocity[1]=zoomRate;
        if(!velocity.dot(velocity)&&!angular.dot(angular)){last=0;return false;}
        last=now;
        view.pan(velocity[0]*dt*.68,velocity[2]*dt*.68);
        view.magnify(exp(zoomRate*zdt*.88));
        view.orbit(V(angular[0],angular[2],-angular[1])*(dt*2.3));
        return true;
    }
    static void test(){
        {
            View3D v;Cloud c;
            for(int j=-18;j<=18;j++)for(int k=-16;k<=16;k++)c.emplace_back(28.f+j,35.f+k,88.f);
            c.emplace_back(-410.f,110.f,270.f);
            v.frame(c);
            if(length(v.pivot-V(28,35,88))>.01)throw runtime_error("Orbit around outlier");
            for(int i=0;i<12;i++){
                v.orbit({.3,.1,0});
                V p=v.R*v.pivot*v.scale(800,460)+v.offset(800,460);
                if(length(p-V(400,230,0))>1e-6)throw runtime_error("Orbit pivot drift");
            }
            V p(350,260,0);auto before=v.unproject(p,800,460);
            v.zoomAt(1.14,350,260,800,460);
            if(length(before-v.unproject(p,800,460))>1e-6)throw runtime_error("Off-center wheel drift");
        }
        {
            // SpaceMouse Pro and 3DxWare KMJ advertise separate collections.
            if(!WheelInput::isKmj(L"\\\\?\\HID#3dxkmj_hidmini&col01#test")||
               WheelInput::isKmj(L"\\\\?\\HID#VID_046D&PID_C24A&MI_00#test")||
               WheelInput::isKmj(L"\\\\?\\HID#VID_256F&PID_C650#test"))
                throw runtime_error("SpaceMouse virtual wheel identification");
            SpaceMouse puck;
            auto& w=puck.wheel;
            HANDLE kmj=&puck,mouse=&w;
            w.virtualMice={kmj};
            if(!w.legacy(true,IMDT_MOUSE))throw runtime_error("Mouse registration fallback");
            w.registered=puck.registered=puck.connected=true;
            if(w.legacy(true,IMDT_MOUSE)||w.legacy(true,IMDT_UNAVAILABLE)||
               !w.legacy(false,IMDT_MOUSE)||!w.legacy(true,IMDT_TOUCHPAD))
                throw runtime_error("SpaceMouse duplicate wheel routing");
            View3D v;
            const BYTE pitch[]={2,180,0,0,0,0,0};
            RAWMOUSE m{};m.usButtonFlags=RI_MOUSE_WHEEL;m.usButtonData=WHEEL_DELTA;
            for(int i=0;i<50;i++){
                double t=5+i*.016;
                if(!puck.report(pitch,sizeof(pitch),t)||!puck.advance(v,t))
                    throw runtime_error("SpaceMouse pitch lost");
                int scroll=w.rawDelta(puck.nativeAxes(),kmj,m);
                if(scroll||v.zoom!=1.)throw runtime_error("Pitch produced scroll zoom");
                if(i==24){
                    int up=w.rawDelta(puck.nativeAxes(),mouse,m);
                    m.usButtonData=USHORT(-WHEEL_DELTA/2);
                    int down=w.rawDelta(puck.nativeAxes(),mouse,m);
                    if(up!=WHEEL_DELTA||down!=-WHEEL_DELTA/2)
                        throw runtime_error("Physical wheel during SpaceMouse rotation");
                }
            }
            if(cv::norm(v.R-M::eye())<.1)throw runtime_error("Pitch did not rotate");
            m.usButtonFlags=RI_MOUSE_HWHEEL;
            if(w.rawDelta(true,mouse,m))throw runtime_error("Horizontal scroll changed zoom");
            m.usButtonFlags=RI_MOUSE_WHEEL;w.virtualMice.clear();
            if(w.rawDelta(true,mouse,m)||!w.legacy(true,IMDT_MOUSE))
                throw runtime_error("Wheel after KMJ unplug");
        }
        for(int i=0;i<6;i++){
            SpaceMouse device;View3D view;
            BYTE b[13]={};b[0]=i<3?1:2;
            b[1+2*(i%3)]=0xa2;b[2+2*(i%3)]=0xfe; // -350
            device.report(b,7,.992);
            if(!device.report(b,7,1)||!device.advance(view,1.016))throw runtime_error("Missed axis");
            double changes[]={view.panX,view.zoom-1,view.panY,view.R(2,1),view.R(1,0),view.R(0,2)};
            for(int j=0;j<6;j++)if((abs(changes[j])>.001)!=(i==j))throw runtime_error("SpaceMouse axis mapping");
            if(device.advance(view,1.2))throw runtime_error("Stale motion");
        }
        View3D view;SpaceMouse d;
        BYTE full[]={1,220,0,180,0,50,0,170,0,51,0,245,0};
        if(d.report(full,6,2)||!d.report(full,13,2)||!d.report(full,13,2.008)||!d.advance(view,2.01))throw runtime_error("Combined report");
        V p(4,5,6),q=view.R*p*view.scale(781,602)+view.offset(781,602);
        if(length(view.unproject(q,781,602)-p)>1e-8||!view.panY||!view.panX||view.zoom<=1)
            throw runtime_error("Landmark projection");
        BYTE fitKey[]={3,2};
        if(!d.report(fitKey,2,2.02)||!d.fit)throw runtime_error("SpaceMouse Fit");
        d.stop();BYTE center[]={1,6,0,0,0,0,0};
        d.report(center,7,3);
        if(d.advance(view,3))throw runtime_error("SpaceMouse drift");
        V anchor(196,205,0),before=view.unproject(anchor,781,602);
        view.zoomAt(1.5,196,205,781,602);
        if(length(before-view.unproject(anchor,781,602))>1e-8)throw runtime_error("Cursor zoom drift");
        V origin=view.offset(781,602);
        view.orbitAbout(V(2,-3,4));
        V diff=view.offset(781,602)-origin;
        if(hypot(diff[0],diff[1])>1e-8)throw runtime_error("Orbit pivot moved the image");
        BYTE step[]={1,94,1,0,0,0,0};
        d.report(step,7,4);d.advance(view,4);
        if(d.velocity[0]>.3)throw runtime_error("Unfiltered input step");
        double previous=view.panX;
        d.report(step,7,4.2);d.advance(view,4.2);
        if(view.panX-previous>.016)throw runtime_error("Delayed frame jump");
        d.report(center,7,4.21);d.advance(view,4.22);
        if(d.velocity[0]>.3||d.advance(view,4.35))throw runtime_error("Release drift");
        // Simulate the split reports, dropped updates and delayed paints
        // of a continuous gesture. Zero packets for one group must not stop
        // the other group, and stalls must never be repaid in a single tick.
        BYTE noSpin[]={2,0,0,0,0,0,0};
        {
            SpaceMouse z;View3D cam;
            BYTE spike[]={1,0,0,94,1,0,0};
            for(int i=0;i<15;i++){
                z.report(i==6?spike:center,7,2+i*.012);z.advance(cam,2+i*.012);
            }
            if(cam.zoom!=1.)throw runtime_error("Isolated zoom spike");
            for(int i=0;i<75;i++){
                double t=3+i*.016+(i>=44?.12:0.);
                z.report(spike,7,t);z.report(noSpin,7,t);double prev=cam.zoom;
                z.advance(cam,t);
                if(cam.zoom/prev>1.0151||cam.zoom<prev)throw runtime_error("Puck zoom jump");
            }
            if(cam.zoom<2.||cam.zoom>3.)throw runtime_error("Puck zoom speed");
        }
        for(int hz:{45,60,90,120}){
            SpaceMouse input;View3D v;
            double now=5;
            for(int i=0;i<2*hz;i++){
                double dt=(i%2?.9:1.1)/hz;
                now+=dt;
                input.report(step,7,now);
                input.report(noSpin,7,now);
                double prev=v.panX;
                if(!input.advance(v,now)||v.panX<=prev||v.panX-prev>.01565)
                    throw runtime_error("Irregular SpaceMouse motion");
            }
            if(v.panX<1.25||v.panX>1.37||cv::norm(v.R-M::eye())>.00001)
                throw runtime_error("SpaceMouse speed depends on frame rate");
            input.stop();
            if(input.advance(v,now+.01))throw runtime_error("Motion after focus loss");
        }
    }
};
