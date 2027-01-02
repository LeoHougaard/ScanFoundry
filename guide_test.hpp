// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "guide_bitmap.hpp"

// Same acquisition path as the desktop. Replay saved poses and hits without
// connecting to the scanner, or exercise a known ridge in noisy planar data.
inline string testLiveSurface(const Capture* saved=nullptr){
    Live a;
    a.data.autoSurface=true;
    Coverage reference;
    if(saved){
        a.coverage.detectPlate(saved->world);reference.detectPlate(saved->world);
    }
    vector<double> times;
    auto ingest=[&](const Frame& f){
        reference.add(f);
        double t=nowSec();a.observe(f);
        times.push_back((nowSec()-t)*1000);
    };
    constexpr double z0=460.5*Coverage::spacing;
    if(saved){
        for(auto& f:saved->frames)ingest(f);
    }else{
        cv::RNG rng(38279);
        for(int k=0;k<20;k++){
            Frame f;f.error=.065;f.pose.t={25.*cos(.68*k),25.*sin(.68*k),0};
            for(int y=-10;y<=10;y++)for(int x=-10;x<=10;x++){
                V p((x+.5)*Coverage::spacing,(y+.5)*Coverage::spacing,z0+(x==0?.11:0)+rng.gaussian(.045));
                f.xyz.emplace_back(p-f.pose.t);
            }
            ingest(f);
        }
    }
    auto& map=a.coverage;
    if(times.empty()||map.cells.size()!=reference.cells.size()||map.metrics()!=reference.metrics())
        throw runtime_error("Preview changed coverage");
    double plain=0,refined=0,crest=0,original=0,maxShift=0;
    int flat=0,ridges=0;
    for(size_t i=0;i<map.cells.size();i++){
        auto& c=map.cells[i];auto& r=reference.cells[i];
        if(c.mean!=r.mean||c.frames!=r.frames||c.blue()!=r.blue()||c.scatter!=r.scatter||c.fit2!=r.fit2)
            throw runtime_error("Preview changed scan geometry");
        P shift=a.surface.sites[i].offset;
        maxShift=max(maxShift,length(V(shift)));
        if(!c.blue()&&shift.dot(shift)!=0)throw runtime_error("Adjusted unconfirmed points");
        if(saved)continue;
        double e=c.mean[2]-z0,q=e+shift[2];
        int x=int(floor(c.mean[0]/Coverage::spacing));
        if(x==0){crest+=q;original+=e;ridges++;}
        else if(abs(x)>1){plain+=e*e;refined+=q*q;flat++;}
    }
    guide::View view;view.points(map,{},&a.surface);
    if(maxShift>LiveSurface::limit+.000001||a.surface.updates>int(times.size())*LiveSurface::maxFits)
        throw runtime_error("Unbounded preview");
    sort(times.begin(),times.end());
    ostringstream o;
    o<<"{\"ok\":true,\"camera_started\":false,\"evidence_unchanged\":true,\"frames\":"<<times.size()
     <<",\"blue\":"<<map.blue<<",\"adjusted\":"<<view.stats.adjusted<<",\"max_shift_mm\":"<<maxShift
     <<",\"coverage_refit_p95_ms\":"<<times[times.size()*95/100]
     <<",\"coverage_refit_mean_ms\":"<<a.surface.seconds*1000/times.size();
    if(!saved){
        if(!flat||!ridges)throw runtime_error("Missing live test geometry");
        o<<",\"plane_rms_before_mm\":"<<sqrt(plain/flat)<<",\"plane_rms_after_mm\":"<<sqrt(refined/flat)
         <<",\"ridge_before_mm\":"<<original/ridges<<",\"ridge_after_mm\":"<<crest/ridges;
    }
    o<<"}";
    return o.str();
}

inline void testGuide(const Stereo& camera){
    using guide::Range;
    {
        Live manual;manual.seconds=0;manual.data.duration=600;
        if(manual.reachedLimit(0,0)||manual.reachedLimit(15500000,10000)||
           !manual.reachedLimit(scanSamples-100,16000)||!manual.reachedLimit(50,scanFrames))
            throw runtime_error("Manual recording capacity");
        manual.seconds=60;
        if(!manual.reachedLimit(100,10)||manual.full)throw runtime_error("Timed recording");
    }
    {
        Capture data;
        Frame fr{Pose{},Cloud{{-.01f,0,300},{.01f,0,300},{.49f,0,300},{.59f,0,300},
                               {1.05f,.2f,300},{-.7f,.2f,300},{0,.7f,300},{0,0,301}},.1};
        data.frames.push_back(fr);data.samples=int(fr.xyz.size());
        SpacedCloud points;points.build(data,.5);
        if(points.xyz.size()>=fr.xyz.size()||points.xyz.size()<4)throw runtime_error("Point reduction");
        for(size_t i=0;i<points.xyz.size();i++)for(size_t j=0;j<i;j++)
            if(length(V(points.xyz[i])-V(points.xyz[j]))<.5)throw runtime_error("Minimum point separation");
    }
    {
        Dashboard dash;dash.layout(1090,710,1,nullptr,nullptr,nullptr);dash.reset();
        guide::View v;v.stats.frames=6;
        v.stats.fx=camera.fx;v.stats.cx=camera.cx;v.stats.cy=camera.cy;
        auto ray=[&](double x,double y,double z){return V(x-camera.cx,y-camera.cy,camera.fx)*(z/camera.fx);};
        V center=ray(640,512,300);
        v.append(P(center),Coverage::confirmed,false,{0,0,-1});
        v.append(P(ray(640,512,340)),Coverage::tentative,false,{0,0,1});
        // A shared map from an older app still carries first hits and live stripes.
        v.append(P(ray(650,512,250)),{96,105,238,255},false,{0,0,-1});
        v.append(P(ray(680,512,252)),Coverage::confirmed,true,{0,0,-1});
        dash.project(v);
        if(dash.front.drawn!=1||dash.hiddenRear!=1)throw runtime_error("Front layer");
        auto h=dash.front.hits.at(0);
        for(int score:{0,50,100}){
            v.dots.front().support=static_cast<signed char>(score+1);
            dash.project(v);
            if(dash.front.hits.at(0).color!=Coverage::gradient(score*.01f))
                throw runtime_error("Live gradient lost");
        }
        if(Coverage::gradient(0)!=Coverage::tentative||Coverage::gradient(1)!=Coverage::confirmed||
           Coverage::gradient(.5f)==Coverage::confirmed)throw runtime_error("Support colors");
        if(abs(h.x-Dashboard::width(dash.cloud)/2)>1)throw runtime_error("Camera center");
        Pose p;p.R=rotation(V(0,1,0),.48);
        p.t=center-p.R*ray(756,510,282);
        v.stats.setPose(p);dash.project(v);
        auto moved=dash.front.hits.at(0);
        if(moved.x<=h.x+20||abs(moved.z-282.)>.01)throw runtime_error("Camera follow");
        dash.manual=true;v.stats.setPose(Pose{});dash.project(v);
        if(dash.front.hits.at(0).x!=moved.x)throw runtime_error("Manual inspection drift");
        dash.camera.pan(6,-4);dash.project(v);
        if(!dash.front.drawn||dash.camera.panX||dash.camera.panY)throw runtime_error("Live pan lost the surface");
        dash.camera.orbit({0,CV_PI,0});dash.project(v);
        if(!dash.front.drawn||dash.hiddenRear)throw runtime_error("Manual orbit hid the measured points");
        dash.reset();dash.project(v);
        if(dash.front.hits.at(0).x!=h.x)throw runtime_error("Follow reset");
        FrontLayer test;
        cv::Mat image=cv::Mat::zeros(100,100,CV_8UC4);test.begin(100,100,6.,.40);
        for(int y=41;y<=59;y+=3)for(int x=41;x<=59;x+=3)
            if(x!=50||y!=50)test.add(x,y,235,{255,151,45,255},1);
        test.add(50,50,247,{96,105,238,255},1);
        test.add(76,50,247,{96,105,238,255},1);
        test.paint(image);
        if(test.occluded!=1||image.at<cv::Vec4b>(50,50)[2]==238||
           image.at<cv::Vec4b>(50,76)[2]!=238)throw runtime_error("Occlusion through narrow holes");
        for(float pitch:{.1f,1.f,3.f,8.f,18.f,100.f}){
            test.begin(100,100,pitch/.65);
            for(int j=0;j<30;j++){
                test.add(22,24,246.9f,Coverage::tentative,pitch,FrontLayer::Gold);
                test.add(22,24,247,Coverage::confirmed,pitch,FrontLayer::Blue);
                test.add(72,24,249,Coverage::confirmed,pitch,FrontLayer::Blue);
                test.add(72,24,247,Coverage::tentative,pitch,FrontLayer::Gold);
            }
            test.paint(image);
            if(test.drawn!=2||test.blue!=1||test.gold!=1||test.hits[0].ink!=FrontLayer::Blue||
               !test.orbitTarget||*test.orbitTarget!=P(72,24,247)||
               test.hits[0].radius>2.13f||test.hits[1].radius>test.hits[0].radius*.56f)
                throw runtime_error("Point density or front color at zoom");
        }
    }
    guide::Meter meter;
    auto test=[&](int depth,bool plate=false,bool clipped=false,int nearZ=200,int farZ=400){
        Sample s;
        if(plate){
            s.markers={{15,-40,331},{85,-30,331},{97,53,331},{57,48,331},{69,-35,331},{-6,34,331}};
            for(int i=0;i<6000;i++)s.xyz.emplace_back(float(3+i%107),float(-51+i%103),331.f);
        }
        auto& cloud=clipped?s.outside:s.xyz;
        if(depth)for(int i=0;i<60;i++)cloud.emplace_back(float(22+i%46),float(-12+i%23),float(depth+(i%3)-1));
        auto result=meter.update(s,camera,{0,0,640,512},nearZ,farZ,0);
        return result;
    };
    auto a=test(221),b=test(277,true),c=test(347),d=test(0);
    auto e=test(0,true),f=test(243,true,true,275,395),g=test(362,false,false,320,392);
    if(a.shift()!=29||c.shift()!=-47||abs(b.mm-277)>1||b.source!=Range::Part||b.shift()!=0||
       d.valid()||e.source!=Range::Plate||e.usable()||abs(f.mm-243)>1||f.shift()<31||
       g.low<320||g.high>392||g.high-g.low<12)
        throw runtime_error("Distance guide regression "+a.json()+b.json()+c.json()+d.json()+e.json()+f.json()+g.json());
    Coverage c0;c0.usePlate({0,0,-1},{0,0,319});
    Frame fr{Pose{},Cloud{{0,0,300}},.1};
    for(int i=0;i<6;i++){
        fr.pose.t[0]=6*i;fr.xyz.front()[0]=float(-6*i);c0.add(fr);
        guide::View v;v.points(c0,{});
        if(v.stats.seen!=1||v.stats.blue!=int(i>=3)||v.stats.red!=int(!i)||v.dots.size()!=size_t(i>0)||
           (i>0&&((v.dots[0].b==255)!=(i>=3)||v.dots[0].live)))throw runtime_error("Live coverage colors");
    }
    guide::View pause;pause.points(c0,Cloud{{0,0,400}});
    if(pause.dots.size()!=1||pause.dots.front().live||pause.stats.blue!=1)
        throw runtime_error("Paused coverage changed");
    Coverage arc;arc.usePlate({0,0,-1},{0,0,300});
    auto visit=[&](int angle,int depth,int range,double rms,int repeats){
        double a=angle*CV_PI/180;
        Frame view{Pose{},Cloud{},rms};
        view.pose.t={range*cos(a),range*sin(a),170};
        for(int k=0;k<20;k++)view.xyz.emplace_back(P(V(k,5,depth)-view.pose.t));
        for(int i=0;i<repeats;i++)arc.add(view);
    };
    visit(71,300,210,.1,4);visit(100,280,210,.65,4);visit(98,280,5,.1,4);
    if(arc.sweep.frames)throw runtime_error("Unsupported view credited");
    visit(120,280,210,.1,10);visit(30,280,210,.1,2);
    if(arc.sweep.count!=1||arc.sweep.current!=6)throw runtime_error("View angle jump");
    visit(30,280,210,.1,1);visit(-240,280,210,.1,6);
    if(arc.sweep.count!=2||arc.sweep.mask!=65)throw runtime_error("Repeated view angle");
    // The two sectors visited above are even. Keep them at the original
    // angle while exposing other sectors at different heights.
    for(int j=0;j<24;j++)visit(120+15*j,280,j%2?115:210,.1,3);
    guide::View covered;covered.points(arc,{});
    if(covered.stats.sweep.count!=24||arc.sweep.high-arc.sweep.low<12)
        throw runtime_error("Full turn and elevation change");
    if(arc.sweep.secondCount!=0)throw runtime_error("Unrelated angles counted as a second height");
    for(int j=0;j<24;j++)visit(120+15*j,280,j%2?210:115,.1,2);
    if(arc.sweep.secondCount)throw runtime_error("Brief tilt counted as a second height");
    for(int j=0;j<24;j++)visit(120+15*j,280,j%2?210:115,.1,1);
    if(arc.sweep.secondCount!=24)throw runtime_error("Second sweep incomplete");
    auto good=c0.cells.front();
    c0.cells.resize(Coverage::capacity,good);c0.blue=0;
    for(int i=0;i<int(c0.cells.size());i++){
        if(i%5)c0.cells[i].frames=2;
        else c0.blue++;
    }
    guide::View full;full.points(c0,{});
    if(full.dots.size()!=guide::View::capacity||full.stats.seen!=Coverage::capacity||
       count_if(full.dots.begin(),full.dots.end(),[](auto& d){return d.b==255;})!=c0.blue)
        throw runtime_error("Display capacity");
    for(auto [w,h]:vector<pair<int,int>>{{900,630},{914,669},{1074,709},{1920,1050},{3200,1750}}){
        Dashboard ui;ui.layout(w,h,1,nullptr,nullptr,nullptr);
        if(ui.meter.bottom-ui.meter.top<158||ui.cloud.right>ui.image.left||ui.cloud.right-ui.cloud.left<460||
           ui.fit.right>=ui.record.left||ui.record.right>=ui.stop.left||ui.stop.bottom>ui.image.top)
            throw runtime_error("Dashboard spacing");
    }
}

// Run the real image pipeline and dashboard against a saved stereo burst.
// No device handles, messages, output files or shared session are created.
inline pair<string,string> guideReplay(const fs::path& dir){
    Stereo camera(dir);
    if(__argc==2){
        testGuide(camera);
        return {R"({"ok":true,"camera_started":false,"synthetic":true,"guide":true})",""};
    }
    Live a;
    a.optics.fx=camera.fx;a.optics.cx=camera.cx;a.optics.cy=camera.cy;
    a.seconds=180;
    int w=1120,h=740,n=2000;
    bool bitmap=false;string mode="recording";
    for(int i=3;i<__argc;i++){
        string token=__argv[i];
        if(token=="--metal")camera.metal=camera.faintReturns=true;
        else if(token=="--auto-surface")camera.autoSurface=true;
        else if(token=="--image")bitmap=true;
        else if(token=="--size"&&i+2<__argc){w=stoi(__argv[++i]);h=stoi(__argv[++i]);}
        else if(token=="--take"&&i+1<__argc)n=stoi(__argv[++i]);
        else if(token=="--state"&&i+1<__argc)mode=__argv[++i];
        else throw runtime_error("Unknown guide option");
    }
    if(camera.metal&&camera.autoSurface)throw runtime_error("Choose one detector.");
    a.data.autoSurface=camera.autoSurface;
    if(n<=0||n>2000)throw runtime_error("Invalid replay length");
    if(mode!="recording"&&mode!="paused"&&mode!="preview"&&mode!="lost")
        throw runtime_error("Invalid replay state");
    ifstream input(__argv[2],ios::binary);
    if(!input)throw runtime_error("Cannot read stereo burst");
    GuideBitmap display(w,h);
    Tracker tracker;
    auto& data=a.data;
    data.object=objectIndex(camera.metal?"metal":"general");
    vector<unsigned char> packet;
    int firstBlue=-1,valid=0,part=0;
    uint32_t bytes;double start=nowSec(),paint=0,update=0;
    vector<int> distances;
    while(data.processed<n&&input.read((char*)&bytes,4)){
        if(bytes<200||bytes>6000000)throw runtime_error("Invalid packet size");
        packet.resize(bytes);
        if(!input.read((char*)packet.data(),bytes))throw runtime_error("Truncated replay");
        if(++data.received<=10)continue;
        auto s=camera.process(packet,true,200,400);
        double begin=nowSec();
        int i=data.processed++;
        data.duration=begin-start;
        auto range=a.meter.update(s,camera,a.roi,200,400,i*.06);
        if(range.usable()){valid++;distances.push_back(range.mm);}
        if(range.source==guide::Range::Part)part++;
        bool hold=(mode=="paused"||mode=="lost")&&data.processed==n;
        a.record=mode!="preview"&&!(hold&&mode=="paused");
        bool locked=false;
        if(a.record&&!hold){
            sampleFrame(s.xyz,s.markers,camera.metal,!camera.metal);
            auto pose=tracker.update(s.markers);
            if(pose&&s.xyz.size()>=40){
                data.frames.push_back({*pose,move(s.xyz),tracker.error});
                if(tracker.flat&&!a.coverage.plate)a.coverage.usePlate(tracker.normal,tracker.center);
                a.observe(data.frames.back());
                locked=true;
            }
        }
        if(a.coverage.blue&&firstBlue==-1)firstBlue=i;
        a.display(s,range,a.record,locked,tracker.support,locked?&data.frames.back():nullptr);
        auto projected=nowSec();update+=projected-begin;
        display.paint(a,true);
        paint+=nowSec()-projected;
    }
    if(!a.monitor)throw runtime_error("No usable stereo frames");
    const auto& v=*a.monitor;
    sort(distances.begin(),distances.end());
    ostringstream out;
    out<<fixed<<setprecision(3)<<"{\"ok\":true,\"camera_started\":false,\"processed\":"<<data.processed
       <<",\"tracking\":"<<data.frames.size()<<",\"first_blue_index\":"<<firstBlue<<",\"display_points\":"<<v.dots.size()
       <<",\"drawn_points\":"<<display.dash.front.drawn<<",\"drawn_blue\":"<<display.dash.front.blue
       <<",\"drawn_gold\":"<<display.dash.front.gold
       <<",\"auto_surface\":"<<(v.stats.autoSurface?"true":"false")
       <<",\"preview_refined_points\":"<<v.stats.adjusted<<",\"preview_fits\":"<<a.surface.updates
       <<",\"coverage_and_refit_ms\":"<<1000*a.surface.seconds/max(1,int(data.frames.size()))
       <<",\"phase\":"<<v.stats.phase<<",\"distance_frames\":"<<valid<<",\"part_frames\":"<<part
       <<",\"distance\":"<<v.stats.range.json()<<",\"width\":"<<w<<",\"height\":"<<h
       <<",\"paint_ms\":"<<paint*1000/data.processed<<",\"update_and_track_ms\":"<<update*1000/data.processed
       <<",\"elapsed_s\":"<<nowSec()-start;
    if(!distances.empty())out<<",\"distance_p10_median_p90_mm\":["<<distances[valid/10]<<","<<distances[valid/2]<<","<<distances[valid*9/10]<<"]";
    out<<","<<a.coverage.metrics()<<"}";
    return {out.str(),bitmap?display.bitmap():string()};
}
