// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "stereo.hpp"
#include "store.hpp"
#include "coverage.hpp"
#include "turntable.hpp"
#include "refine.hpp"
#include "shared.hpp"
#include "plate.hpp"
#include "sampling.hpp"
#include <tlhelp32.h>
#include <sys/stat.h>

fs::path appDir,outputDir,stateDir;
struct Live {
    atomic<bool> stop{false},record{false},done{false};
    atomic<int> received{0};
    bool cli=false;
    bool agentStartedRecording=false;
    StorageUse storageUse()const{
        return cli||agentStartedRecording?StorageUse::Agent:StorageUse::Desktop;
    }
    atomic<bool> temporary{false};
    bool replayData=false;
    bool calibrate=false,full=false;
    plate::Routine routine;
    bool turntable=false;
    int seconds=180;
    atomic<ULONGLONG> heartbeat{0};
    bool reachedLimit(int samples,size_t frames){
        int remaining=scanCapacity(samples,frames);
        optics.capacityPct=clamp(remaining*100/scanCapacity(0,0),0,100);
        full=remaining<=0;
        return full||(seconds>0&&data.duration>=seconds);
    }
    mutex imageLock,packetLock;
    condition_variable ready;
    vector<unsigned char> packet;
    cv::Mat preview;
    guide::Meter meter;
    guide::Stats optics;
    shared_ptr<const guide::View> monitor;
    cv::Rect roi{0,0,640,512};
    string status="Starting USB...",failure;
    Capture data;
    Coverage coverage;
    LiveSurface surface;
    void observe(const Frame& f){
        if(data.autoSurface)surface.add(coverage,f);
        else coverage.add(f);
    }
    bool ended=false;
    string sid;
    void message(string text){lock_guard<mutex> lk(imageLock);status=move(text);}
    void publish(string phase,int dots=0,int used=0,int stripes=0,int points=0,double fit=0){
        auto tmp=stateDir/(sid+".tmp");
        ofstream out(tmp);
        out<<fixed<<setprecision(4)<<"{\"session\":\""<<sid<<"\",\"pid\":"<<GetCurrentProcessId()
           <<",\"time\":"<<chrono::duration<double>(chrono::system_clock::now().time_since_epoch()).count()
           <<",\"phase\":\""<<phase<<"\",\"active\":"<<((phase=="done"||phase=="failed")?"false":"true")
           <<",\"visible_markers\":"<<dots<<",\"matched_markers\":"<<used<<",\"lines\":"<<stripes
           <<",\"points_in_view\":"<<points<<",\"marker_fit_mm\":"<<fit<<","<<data.metrics();
        if(calibrate)out<<",\"operation\":\"plate\",\"completed_views\":"<<routine.views.size()<<",\"guide\":"<<quoted(routine.guidance);
        else{
            out<<","<<coverage.metrics()<<",\"memory_only\":"<<(temporary?"true":"false");
            if(monitor){
                auto& frame=monitor->stats;
                out<<",\"distance\":"<<frame.range.json()
                   <<",\"preview_refined_points\":"<<frame.adjusted
                   <<",\"preview_age_ms\":"<<GetTickCount64()-frame.tick;
            }
        }
        if(!data.base.empty())out<<",\"capture\":\""<<data.base.filename().string()<<"\"";
        if(!failure.empty())out<<",\"error\":"<<quoted(failure);
        out<<"}";out.close();
        MoveFileExW(tmp.c_str(),(stateDir/"status.json").c_str(),MOVEFILE_REPLACE_EXISTING);
    }
    void display(Sample& s,const guide::Range& distance,bool recording,bool locked,
                 int matched,const Frame* latest){
        auto view=make_shared<guide::View>();
        auto& stats=view->stats;
        if(latest)optics.setPose(latest->pose);
        stats=optics;
        stats.range=distance;
        stats.frames=int(data.frames.size());
        stats.tick=GetTickCount64();
        stats.phase=recording?(locked?guide::Stats::Scanning:guide::Stats::Lost):
                    stats.frames?guide::Stats::Paused:guide::Stats::Preview;
        stats.object=data.object;
        stats.temporary=temporary;
        stats.visible=int(s.markers.size());stats.matched=recording&&locked?matched:0;
        stats.lines=s.lines;stats.fps=int(data.processed/max(.1,data.duration));
        stats.seconds=int(data.duration);stats.limit=seconds;
        view->points(coverage,s.xyz,data.autoSurface?&surface:nullptr);
        lock_guard<mutex> lk(imageLock);
        preview=s.preview;monitor=move(view);
    }
    void receiveCommand(){
        auto path=stateDir/(sid+".json");
        ifstream f(path);
        if(!f)return;
        string line;getline(f,line);f.close();fs::remove(path);
        if(line.find("\"stop\"")!=string::npos)stop=true;
        if(calibrate)return;
        if(line.find("\"pause\"")!=string::npos)record=false;
        if(line.find("\"record\"")!=string::npos){
            // An agent can also initiate recording from a desktop preview.
            // A remote resume of an existing manual scan keeps its owner.
            if(!cli&&!record&&data.frames.empty()){
                agentStartedRecording=true;
                if(spaceShortfall(availableSpace(outputDir),captureBudget,storageUse()))temporary=true;
            }
            record=true;
        }
    }
};
static Live *device=nullptr;
static bool cancelled(){
    // A stalled processor must not leave the camera streaming indefinitely.
    return device->stop.load()||GetTickCount64()-device->heartbeat.load()>30000;
}
static void deliver(const unsigned char* p,DWORD n){
    auto& live=*device;
    if(++live.received<=10 || n<200 || n>6000000)return;
    lock_guard<mutex> lk(live.packetLock);
    live.packet.assign(p,p+n);
    live.ready.notify_one();
}
bool otherScanner(){
    HANDLE h=CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS,0);
    PROCESSENTRY32W item{};item.dwSize=sizeof(item);
    bool busy=false;
    if(Process32FirstW(h,&item))do{
        if(!_wcsicmp(item.szExeFile,L"RevoScan6.exe")||!_wcsicmp(item.szExeFile,L"RevoMetro.exe")||
           !_wcsicmp(item.szExeFile,L"inspire-mf.exe")){busy=true;break;}
    }while(Process32NextW(h,&item));
    CloseHandle(h);
    return busy;
}
void cameraThread(Live& live,string& err){
    try{
        check(CoInitializeEx(nullptr,COINIT_MULTITHREADED));
        check(MFStartup(MF_VERSION));
        camera(true,true,false,512,live.data.preset,true);
    }catch(HRESULT hr){
        char code[64];sprintf_s(code,"USB camera error 0x%08lx",hr);err=code;
    }catch(exception& e){err=e.what();}
    MFShutdown();CoUninitialize();
    lock_guard<mutex> lk(live.packetLock);live.ended=true;live.ready.notify_one();
}
void capture(Live& live){
    Shared feed;
    int fd=-1;
    bool owned=false;
    auto &data=live.data;
    try{
        fs::create_directories(stateDir);
        fd=_wopen((stateDir/"camera.lock").c_str(),_O_BINARY|_O_RDWR|_O_CREAT,_S_IREAD|_S_IWRITE);
        if(fd<0||_locking(fd,_LK_NBLCK,1)!=0)throw runtime_error("Scanner busy. Run inspire status.");
        if(otherScanner())throw runtime_error("Close other scanner applications first.");
        owned=true;
        device=&live;
        live.sid=stamp().substr(6)+"_"+to_string(GetCurrentProcessId());
        feed.begin(live.sid,live.turntable,data.preset,live.seconds);
        live.publish("starting");
        // Budget both the archive and registered cloud before opening USB.
        // Diagnostic recordings need up to 24 MB of stereo plus 2,000 views.
        if(live.calibrate)ensureSpace(outputDir,1000000ULL,live.storageUse());
        else if(!live.temporary){
            auto budget=captureBudget+(live.replayData?74000000:0);
            if(!live.cli&&spaceShortfall(availableSpace(outputDir),budget,live.storageUse()))live.temporary=true;
            else ensureSpace(outputDir,budget,live.storageUse());
        }
        // Explicit opt-in for offline stereo regression tests. Bound memory
        // and hold the original compressed packets until USB has closed.
        vector<unsigned char> replay;
        vector<Observation> rawViews;
        double nextReplay=0;
        Stereo processor(appDir);Tracker tracker;
        live.optics.fx=processor.fx;live.optics.cx=processor.cx;live.optics.cy=processor.cy;
        data.markerModel=1;
        processor.metal=data.metal;
        processor.autoSurface=!live.calibrate&&data.autoSurface;
        Correction active=Correction::read(appDir,stateDir);
        data.profile=active.id;
        processor.calibrating=live.calibrate;
        processor.faintReturns=data.faintReturns=processor.autoSurface||
            (!live.calibrate&&data.metal&&data.object==objectIndex("metal"));
        if(!live.calibrate)processor.profile=active;
        data.camera=processor.profile;
        data.calibrationKey=Correction::key(appDir);
        vector<Observation> all;
        int rawSamples=0;
        double lastSaved=-1;
        double start=0,last=0,started=nowSec(),lastView=0;
        string err;
        live.heartbeat=GetTickCount64();
        thread cameraWorker(cameraThread,ref(live),ref(err));
        try{
            vector<unsigned char> packet;
            while(!live.stop){
                live.heartbeat=GetTickCount64();
                if(nowSec()-last>.20)live.receiveCommand();
                {
                    unique_lock<mutex> lk(live.packetLock);
                    live.ready.wait_for(lk,chrono::milliseconds(150),[&]{return live.ended||!live.packet.empty();});
                    if(live.ended)break;
                    if(live.packet.empty()){
                        if(nowSec()-started>18)throw runtime_error("Camera timeout. Check USB.");
                        continue;
                    }
                    live.packet.swap(packet);live.packet.clear();
                }
                started=nowSec();
                if(start==0)start=started;
                const bool recording=live.record.load();
                const bool retain=recording&&started-lastSaved>=(live.replayData?.046:.027);
                // During motion the previous pose belongs to another image.
                // Only render a recording preview on a tracked sample tick.
                bool show=started-lastView>(live.cli?.095:.055)&&(!recording||retain||live.calibrate);
                if(live.calibrate&&!show)continue;
                cv::Rect roi;
                {lock_guard<mutex> lk(live.imageLock);roi=live.roi;}
                Sample obs=processor.process(packet,show,data.nearMM,data.farMM,roi);
                data.received=live.received;data.processed++;
                if(live.replayData&&recording&&started>=nextReplay&&replay.size()+4+packet.size()<=24000000){
                    uint32_t n=uint32_t(packet.size());
                    for(int j=0;j<4;j++)replay.push_back((n>>(8*j))&255);
                    replay.insert(replay.end(),packet.begin(),packet.end());
                    nextReplay=started+.38;
                }
                if(live.calibrate){
                    auto reading=plate::measure(processor,obs);
                    auto& routine=live.routine;
                    routine.update(reading,started,obs.preview);
                    data.duration=started-start;
                    lastView=started;
                    {lock_guard<mutex> lk(live.imageLock);live.preview=obs.preview;}
                    live.message(routine.guidance+"     /     "+to_string(max(0,live.seconds-int(data.duration)))+" s remaining");
                    if(started-last>.2){
                        live.publish("calibrating",reading.count,0,reading.lines,int(obs.xyz.size()));
                        last=started;
                    }
                    feed.sync(live,true);
                    if(routine.complete()||data.duration>=live.seconds)live.stop=true;
                    continue;
                }
                int points=int(obs.xyz.size());
                guide::Range distance;
                if(show)distance=live.meter.update(obs,processor,roi,data.nearMM,data.farMM,started);
                bool locked=tracker.loss==0&&tracker.support>=4;
                // Time-stratify the turntable samples to cover an entire
                // revolution even with dense returns and limited disk space.
                if(retain){
                    lastSaved=started;
                    data.correctedMarkers+=obs.correctedTargets;
                    data.recovered+=obs.recovered;
                    data.sensitive+=obs.sensitive;
                    bool centered=data.object>=0&&data.object<int(size(objects))&&objects[data.object].crop==3;
                    data.priorityFrames+=sampleFrame(obs.xyz,obs.markers,centered,
                        data.object==objectIndex("general")||data.object==objectIndex("dark"));
                    points=int(obs.xyz.size());
                    if(live.replayData&&rawViews.size()<2000)
                        rawViews.push_back({started-start,obs.markers,obs.xyz});
                    rawSamples+=points;
                    all.push_back({started-start,obs.markers,obs.xyz});
                    auto pose=tracker.update(obs.markers);
                    if(pose && points>=40){
                        data.samples+=points;
                        data.frames.push_back({*pose,move(obs.xyz),tracker.error});
                        data.frames.back().seconds=started-start;
                        if(tracker.flat&&!live.coverage.plate)live.coverage.usePlate(tracker.normal,tracker.center);
                        live.observe(data.frames.back());
                        locked=true;
                    }else {data.rejected++;locked=false;}
                }
                data.duration=nowSec()-start;
                if(show){
                    const Frame* latest=retain&&locked&&!data.frames.empty()?&data.frames.back():nullptr;
                    live.display(obs,distance,recording,locked,tracker.support,latest);
                    lastView=started;
                }
                if(started-last>.20){
                    string phase=live.record?(locked?"recording":"tracking_lost"):"preview";
                    live.receiveCommand();
                    live.publish(phase,int(obs.markers.size()),tracker.support,obs.lines,points,tracker.error);
                    ostringstream msg;msg<<(live.record?(locked?"Recording":"Tracking lost"):"Preview")
                       <<"     /     "<<obs.markers.size()<<" markers     /     "<<obs.lines<<" lines     /     "
                       <<int(data.processed/max(.1,data.duration))<<" fps";
                    if(live.record&&!locked)msg<<(points<40?"   /   Aim at a surface with laser returns":"   /   Bring more markers into view");
                    else if(live.record)msg<<"   /   "<<live.coverage.cells.size()<<" seen"
                        <<(live.coverage.limited?" (map full)":"");
                    live.message(msg.str());last=started;
                }
                if(show)feed.sync(live,true);
                if(live.reachedLimit(max(data.samples,rawSamples),all.size()))live.stop=true;
            }
        }catch(exception& e){live.failure=e.what();}
        live.stop=true;
        live.message(live.calibrate?"Finishing plate check...":live.temporary?"Stopping and reviewing...":"Stopping and saving...");
        feed.sync(live);
        live.publish("stopping");
        cameraWorker.join();
        data.world=tracker.world;
        if(!all.empty()){
            live.message(live.turntable?"Fitting the turntable axis...":"Refining marker positions...");
            // Keep timed marker observations for offline calibration checks.
            for(auto& o:all)for(auto p:o.dots)
                data.observations.emplace_back(o.time,p[0],p[1],p[2]);
            if(live.turntable){
                TableFit().refine(all,data);
            }else{
                MovingFit().fit(all,data);
                discardIsolated(data);
                data.stabilized=stabilize(data,all);
            }
            live.coverage.rebuild(data);
        }
        double scale=1000./max(1,data.processed);
        data.jpeg=processor.jpegTime*scale;data.rect=processor.rectTime*scale;
        data.markers=processor.detectTime*scale;data.lines=processor.stripeTime*scale;
        if(!err.empty())live.failure=err;
        if(live.calibrate){
            if(live.routine.complete()&&live.failure.empty()){
                auto& routine=live.routine;
                routine.evaluate(active);routine.candidate.id=live.sid;
                ofstream report(outputDir/("Plate_"+live.sid+".json"));
                report.exceptions(ios::badbit|ios::failbit);report<<routine.json();report.close();
                live.message(routine.summary);
            }else live.message("Calibration stopped. Settings unchanged.");
        }else if(data.samples){
            // A desktop scan can stay available for measurement if the free
            // space changed during a turn. Never silently drop a CLI export.
            if(!live.cli&&!live.temporary&&spaceShortfall(availableSpace(outputDir),captureBytes(data),live.storageUse()))live.temporary=true;
            if(!live.temporary)saveCapture(data,outputDir,live.storageUse());
            string msg=live.temporary?"RAM only. Use Check block or Save scan.   /   ":data.savedLabel()+"   /   ";
            msg+=to_string(data.frames.size())+" frames   /   ";
            if(data.table)msg+="Largest gap "+to_string(int(ceil(data.gap)))+" deg";
            else msg+=to_string(data.rejected)+" rejected";
            live.message((live.full?"Pass full. Combine another scan to continue.   /   ":"")+msg);
        }else if(data.rejected)live.failure="No registered frames. Keep five or more markers visible.";
        else live.message("Preview stopped.");
        if(!replay.empty()&&fs::space(outputDir).available>100000000000ULL+replay.size()){
            auto path=data.base.empty()?outputDir/live.sid:data.base;
            ofstream out(path.wstring()+L"_stereo.bin",ios::binary);
            out.write((char*)replay.data(),replay.size());
            out.close();
            if(!rawViews.empty()&&fs::space(outputDir).available>100050000000ULL){
                ofstream raw(path.wstring()+L"_views.bin",ios::binary);
                raw.write("IFV1",4);
                for(auto& v:rawViews){
                    uint32_t counts[]={uint32_t(v.dots.size()),uint32_t(v.points.size())};
                    raw.write((char*)&v.time,8);raw.write((char*)counts,8);
                    raw.write((char*)v.dots.data(),counts[0]*24);
                    raw.write((char*)v.points.data(),counts[1]*12);
                }
            }
        }
    }catch(exception& e){live.failure=e.what();}
    if(!live.failure.empty())live.message(live.failure);
    if(owned){live.publish(live.failure.empty()?"done":"failed");feed.sync(live,false,true);device=nullptr;}
    if(fd>=0)_close(fd);
    live.done=true;
}
