// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
// Only the process-specific hidden class participates in this check. It
// cannot raise or send a request to an interactive desktop window.
inline string Studio::checkLaunch(const wstring& windowClass){
    using desktop::Action;
    using desktop::Reply;
    using desktop::Request;
    desktop::Startup again;
    HWND existing=again.acquire(windowClass);
    if(!launchTest||!offlineTest||existing!=win||IsWindowVisible(win))
        throw runtime_error("Hidden window not reused");
    auto file=Request::view(__argv[2],false);
    auto send=[&](const Request& request,Reply expected=Reply::Accepted){
        if(desktop::deliver(existing,request)!=expected)throw runtime_error("Unexpected launch response");
    };
    send({});
    send({Action::Calibrate});
    send({Action::Calibrate});
    if(wizard!=Prepare||job!=Idle)throw runtime_error("Calibration must wait for Begin");
    send(file,Reply::Busy);
    act(Stop);
    for(auto state:{Camera,Watching,Meshing,Saving}){
        job=state;
        send({});
        send(file,Reply::Busy);
        send({Action::Calibrate},Reply::Busy);
        if(job!=state||live->stop||live->record)throw runtime_error("Launch disturbed the active task");
    }
    job=Idle;
    unsaved=true;send(file,Reply::Unsaved);unsaved=false;
    picks.push_back({1,2,3});send(file,Reply::Unsaved);picks.clear();
    other.picks.push_back({1,2,3});send(file,Reply::Unsaved);other.picks.clear();
    // Reject arbitrary commands, paths and malformed interprocess payloads.
    wchar_t bad[]=L"C:\\invalid.exe";
    COPYDATASTRUCT packet{ULONG_PTR(Action::View),sizeof(bad),bad};
    if(Request::read(&packet))throw runtime_error("Unrelated file accepted");
    packet.dwData=0;packet.cbData=sizeof(wchar_t);bad[0]=0;
    if(Request::read(&packet))throw runtime_error("Unknown launch action accepted");
    packet.dwData=ULONG_PTR(Action::Calibrate);packet.cbData=sizeof(bad);
    if(Request::read(&packet))throw runtime_error("Invalid calibration request accepted");
    packet.cbData=1;
    if(Request::read(&packet))throw runtime_error("Truncated launch request accepted");
    send(file);
    if(job!=Loading)throw runtime_error("File was not forwarded");
    while(!live->done)Sleep(5);
    tick();
    if(job!=Idle||!saved.samples||!heat)throw runtime_error("Missing forwarded scan. "+note);
    auto data=saved.samples;
    send({});
    if(saved.samples!=data||!heat||job!=Idle)throw runtime_error("Activation changed the active view");
    return string("{\"ok\":true,")+desktop::identity+
        ",\"camera_started\":false,\"reused\":true,\"protected\":true,\"samples\":"+to_string(data)+"}";
}

// Rebuild two real meshes, then make every comparison from those exact
// buffers. No temporary PLY, user profile, scanner or shared session.
inline string Studio::checkEdits(){
    if(!offlineTest||!saved.samples)throw runtime_error("Offline recording required");
    int before=saved.samples;
    auto finish=[&](){while(!live->done)Sleep(5);tick();};
    auto leftHalf=[&](){
        if(!lasso.active)act(Lasso);
        int x=viewport.left+1,y=viewport.top+1,end=(viewport.left+viewport.right)/2;
        mouseDown(WM_LBUTTONDOWN,x,y);mouseMove(end,y);
        mouseMove(end,viewport.bottom-2);mouseUp(WM_LBUTTONDOWN,x,viewport.bottom-2,false);
        if(!lasso.selected()||!IsWindowEnabled(item(RemoveSelected)))throw runtime_error("No lasso");
        act(RemoveSelected);
    };
    camera.R=M::eye();camera.frame(view);
    leftHalf();
    int kept=saved.samples;
    if(kept<=0||kept>=before||!faces.empty())throw runtime_error("Lasso failed");
    auto check=[&](){
        auto original=loadSource(__argv[2]);
        for(size_t i=0;i<original.frames.size();i++)
            if(saved.frames[i].xyz!=original.frames[i].xyz)throw runtime_error("Undo changed samples");
    };
    if(__argc>=5){
        act(Build);finish();
        if(faces.empty()||current.inputSamples>kept)throw runtime_error("Edited mesh failed. "+note);
        act(Heat);act(UndoCut);check();
        if(!faces.empty()||!other.mesh.faces.empty())throw runtime_error("Stale preview after undo");
        additions={__argv[3],__argv[3]};start(Adding,__argv[3]);finish();
        if(sources.size()!=1||saved.samples!=before||live->failure.empty())throw runtime_error("Partial combine");
        alignment=Alignment{};additions={__argv[3],__argv[4]};start(Adding,__argv[3]);finish();
        if(sources.size()!=3||saved.samples<=before)throw runtime_error("Batch combine failed. "+note);
        act(Build);finish();
        if(faces.empty()||current.inputSamples<=before)throw runtime_error("Missing passes in mesh. "+note);
    }else{
        act(UndoCut);check();
    }
    return "{\"ok\":true,\"camera_started\":false,\"passes\":"+to_string(sources.size())+
        ",\"deleted\":"+to_string(before-kept)+",\"triangles\":"+to_string(faces.size())+"}";
}

inline string Studio::checkReview(int alternative){
    if(!offlineTest||!saved.samples)throw runtime_error("Missing offline capture");
    auto finish=[&]{
        if(job!=Idle){while(!live->done)Sleep(5);tick();}
        if(!live->failure.empty())throw runtime_error(note);
    };
    auto captionOf=[&](int id){char s[100]{};GetWindowTextA(item(id),s,100);return string(s);};
    auto original=MeshRecipe(max(0,saved.object));
    auto trial=MeshRecipe(alternative);
    if(trial==original)throw runtime_error("Choose a different comparison preset");
    for(int i=0;i<int(size(objects));i++){
        MeshRecipe custom(i);
        for(int step=0;step<2;step++){
            auto encoded=MeshRecord::encode(custom,saved);
            auto restored=MeshRecord::decode(encoded,saved);
            if(!restored||!(*restored==custom))throw runtime_error("Settings round trip");
            custom.onePiece=true;custom.recordedDepth=true;custom.confidence=.75;
            custom.detail=custom.refineFrames=true;custom.repeat="views";custom.pitch=2;
        }
    }
    for(double width:featureWidths){
        MeshRecipe m(0);
        m.precisionMode=true;
        m.featureMM=width;m.pitch=featureGrid(m.pitch,width);
        auto restored=MeshRecord::decode(MeshRecord::encode(m,saved),saved);
        if(!restored||!(*restored==m))throw runtime_error("Detail target settings lost");
        if(width>0){
            m.recordedDepth=true;
            if(MeshRecord::decode(MeshRecord::encode(m,saved),saved))
                throw runtime_error("Detail target accepted without stereo");
        }
    }
    if(MeshRecord::decode("{}",saved)||MeshRecord::decode(string(5000,'{'),saved))
        throw runtime_error("Invalid settings accepted");
    auto sampleCount=saved.samples;
    auto recorded=saved.object;
    if(!(draft==original)||captionOf(Build)!="Preview mesh")throw runtime_error("Incorrect recording defaults");
    act(ScanTab);
    alt=true;
    for(int i=0;i<int(size(scanChoices));i++){
        act(Card0+i);
        if(scanObject!=scanChoices[i]||objects[scanObject].metal||!alt)
            throw runtime_error("Scene choice changed the laser mode");
    }
    act(Card0+1);act(ReviewTab);
    if(!(draft==original)||scanObject!=objectIndex("small"))throw runtime_error("Setup choices changed the recording");
    act(Build);finish();project();
    if(!currentMesh()||exported||!current.file.empty()||other.available()||showingB)
        throw runtime_error("First preview was not in memory");
    size_t trianglesA=faces.size();auto bufferA=faces.data();
    camera.mouseOrbit(13,-6);camera.mouseZoom(1.);camera.pan(.05,-.02);
    auto inspection=camera;
    picks.push_back(V(current.points.front()));
    auto mark=picks.front();
    act(Options);stage(trial);act(Options);
    if(!changed()||captionOf(Build)!="Update preview"||!pageButton(Revert))
        throw runtime_error("Unbuilt settings presented as an export");
    act(Revert);
    if(!currentMesh()||faces.data()!=bufferA)throw runtime_error("Undo lost the original geometry");
    unsaved=true;
    stage(trial);act(Build);finish();project();
    if(!currentMesh()||!other.available()||!showingB||!picks.empty()||exported||
       IsWindowEnabled(item(Build))||!pageButton(SlotA)||!pageButton(SlotB))
        throw runtime_error("RAM preview or comparison controls");
    size_t trianglesB=faces.size();auto bufferB=faces.data();
    unsaved=false;buttons();
    for(int slot:{SlotA,SlotB,SlotA,SlotB}){
        act(slot);project();
        bool b=slot==SlotB;
        if(job!=Idle||showingB!=b||faces.data()!=(b?bufferB:bufferA)||
           !(draft==(b?trial:original))||!currentMesh()||!current.file.empty()||
           (b?!picks.empty():picks.size()!=1||length(picks.front()-mark)>1.e-8))
            throw runtime_error("Comparison changed a mesh, landmark or preset");
        if(cv::norm(camera.R-inspection.R)>1.e-10||camera.zoom!=inspection.zoom||
           camera.panX!=inspection.panX||camera.panY!=inspection.panY||length(camera.pivot-inspection.pivot)>1.e-9)
            throw runtime_error("Comparison moved the camera");
    }
    // Simulate an invalid filter on one pass. A failure must not evict
    // either preview or expose the failed settings as a saveable mesh.
    auto invalid=trial;invalid.repeat="passes";
    stage(invalid);
    if(!replacesPicks())throw runtime_error("Pending rebuild could silently lose landmarks");
    act(Build);
    if(job!=Meshing)throw runtime_error("A changed recipe did not trigger reconstruction");
    while(!live->done)Sleep(5);tick();
    if(live->failure.empty()||!currentMesh()||faces.data()!=bufferB||!(draft==trial))
        throw runtime_error("Failed preview damaged the last result");
    act(Restore);
    if(!(draft==original)||!cached()||replacesPicks())throw runtime_error("Reset lost the original settings");
    act(Build);
    if(job!=Idle||faces.data()!=bufferA||!currentMesh()||scanObject!=objectIndex("small")||
       !alt||saved.samples!=sampleCount||saved.object!=recorded)throw runtime_error("Reset changed scan settings");
    act(Heat);act(Build);
    if(job!=Idle||!meshVisible()||faces.data()!=bufferA||exported)throw runtime_error("Coverage exported a mesh");
    ostringstream out;
    out<<"{\"ok\":true,\"camera_started\":false,\"samples\":"<<saved.samples
       <<",\"a\":"<<quoted(objects[original.object].id)<<",\"b\":"<<quoted(objects[trial.object].id)
       <<",\"triangles_a\":"<<trianglesA<<",\"triangles_b\":"<<trianglesB
       <<",\"cached_comparison\":true,\"failure_recovered\":true,\"camera_preserved\":true}";
    return out.str();
}

// Exercise the same mouse handlers on the offline viewer. Never capture or
// inject input into the user's active window.
inline void Studio::checkMouse(){
    if(!offlineTest||!hasView())throw runtime_error("Missing offline view");
    bool liveView=inScan();
    auto& v=liveView?dashboard.camera:camera;
    auto old=v;
    int width=viewport.right-viewport.left,height=viewport.bottom-viewport.top;
    int x=viewport.left+width/2,y=viewport.top+height/2;
    auto mouse=[&](UINT msg,int dx=0,int dy=0,WPARAM state=0){
        proc(win,msg,state,MAKELPARAM(x+dx,y+dy));
    };
    if(meshVisible()&&!edgeProfile&&!zbuffer.empty()){
        cv::Point at;
        // Stay clear of the overlaid view and lighting controls.
        auto safe=zbuffer.rowRange(0,max(1,zbuffer.rows-u(112)));
        cv::minMaxLoc(safe,nullptr,nullptr,&at);
        if(safe.at<float>(at)>=1e6)throw runtime_error("No mesh in pick area");
        x=viewport.left+at.x;y=viewport.top+at.y;
        mouse(WM_LBUTTONDOWN);mouse(WM_MOUSEMOVE,1,1);
        if(!picks.empty()||drag)throw runtime_error("Pick before release");
        mouse(WM_LBUTTONUP);
        if(picks.size()!=1)throw runtime_error("Mesh click lost");
        mouse(WM_LBUTTONDOWN);mouse(WM_LBUTTONUP,0,0,MK_SHIFT);
        if(!picks.empty())throw runtime_error("Shift-click undo lost");
        x=viewport.left+width/2;y=viewport.top+height/2;
    }
    v=View3D{};
    mouse(WM_LBUTTONDOWN);mouse(WM_MOUSEMOVE,25);mouse(WM_RBUTTONUP,25);
    if(!drag||dragButton!=WM_LBUTTONDOWN)throw runtime_error("Wrong button ended drag");
    mouse(WM_LBUTTONUP,25);
    double a=20.*CV_PI/180.;
    if(dragButton||!picks.empty()||cv::norm(v.R-rotation(V(0,-1,0),a))>1e-8||
       (liveView&&!dashboard.manual))throw runtime_error("Mouse yaw or drag picked a landmark");
    mouse(WM_LBUTTONDOWN);mouse(WM_LBUTTONUP,0,25);
    mouse(WM_LBUTTONDOWN);mouse(WM_MOUSEMOVE,25);mouse(WM_LBUTTONUP,25);
    if(cv::norm(v.R-rotation(V(0,-1,0),a)*rotation(V(1,0,0),a)*rotation(V(0,-1,0),a))>1e-8)
        throw runtime_error("View-relative mouse rotation");
    v=View3D{};
    mouse(WM_LBUTTONDOWN);mouse(WM_LBUTTONUP,0,200);
    if(cv::norm(v.R-rotation(V(1,0,0),8*a))>1e-8)throw runtime_error("Mouse stopped at pole");
    auto rolled=v.R=rotation(V(0,0,1),1.54)*v.R;
    mouse(WM_LBUTTONDOWN);mouse(WM_LBUTTONUP,25);
    if(cv::norm(v.R-rotation(V(0,-1,0),a)*rolled)>1e-8)throw runtime_error("Rolled mouse axis");
    v=View3D{};
    mouse(WM_RBUTTONDOWN);mouse(WM_MOUSEMOVE,20,-8);mouse(WM_RBUTTONUP,20,-8);
    mouse(WM_MBUTTONDOWN);mouse(WM_MBUTTONUP,10,18);
    auto center=V(width*.5,height*.5,0);
    if(cv::norm(v.R-M::eye())>1e-9||length(v.anchor(width,height)-center-V(30,10,0))>1e-8)
        throw runtime_error("Right and middle drag must pan pixel for pixel");
    auto world=v.unproject(center,width,height);
    POINT cursor{viewport.left+width/3,viewport.top+height/3};
    ClientToScreen(win,&cursor);wheelZoom(WHEEL_DELTA,cursor);
    if(abs(v.zoom-1./.9)>1e-9||length(v.unproject(center,width,height)-world)>1e-8)
        throw runtime_error("Centered wheel zoom");
    mouse(WM_LBUTTONDOWN);mouse(WM_CANCELMODE);mouse(WM_LBUTTONUP,30);
    if(dragButton||!picks.empty()||cv::norm(v.R-M::eye())>1e-9)
        throw runtime_error("Cancelled gesture affected the viewer");
    v=old;
    if(liveView){
        dashboard.manual=false;wheelZoom(-WHEEL_DELTA,cursor);
        if(dashboard.manual||v.zoom>=old.zoom)throw runtime_error("Wheel interrupted scanner follow");
        v=old;
    }else{scene.release();project();}
}

// Read the last submitted swap-chain buffer, never the desktop. Check all
// rows, including the quarter and midpoint, during rotation and resizing.
inline string Studio::checkPresentation(bool fallback){
    if(fallback)presenter.error=E_NOTIMPL;
    int frames=0,rows=0,burstFrames=0;
    auto require=[](HRESULT hr){
        if(FAILED(hr))throw runtime_error("Presentation test failed, HRESULT "+to_string(long(hr)));
    };
    for(int pass=0;pass<(saved.samples?3:2);pass++){
        if(pass==2){
            // Replay actual saved observations in the shared live layout.
            // No live job, shared-memory connection or USB handle is opened.
            Coverage map;map.rebuild(saved);
            auto frame=make_shared<guide::View>();
            frame->stats.frames=int(saved.frames.size());
            frame->stats.phase=guide::Stats::Scanning;
            frame->stats.setPose(saved.frames.front().pose);
            frame->points(map,{});
            live->monitor=frame;live->preview=cv::Mat::zeros(512,640,CV_8UC4);
            job=Watching;buttons();
        }
        SetWindowPos(win,nullptr,0,0,pass?3840:1680,pass?2114:1024,SWP_NOMOVE|SWP_NOZORDER|SWP_NOACTIVATE);
        GuideBitmap out(w,h);
        int width=viewport.right-viewport.left,height=viewport.bottom-viewport.top;
        ViewPresenter::Ptr<ID3D11Texture2D> staging;
        int x=viewport.left+width/2,y=viewport.top+height/2;
        for(int i=0;i<14;i++){
            if(i==1)mouseDown(WM_LBUTTONDOWN,x,y);
            // Queue a quick change of direction without blocking on the
            // GPU for readback after each frame. Check the next frame in
            // full, with both buffers reused several times in between.
            if(i==7)for(int dx:{200,240,274,214,156,115}){
                mouseMove(x+dx,y+30);paint(out.dc);burstFrames++;
                if(!fallback&&!presenter.attached)throw runtime_error("Presentation lost during motion");
            }
            if(i>0&&i<13)mouseMove(x+i*26,y+(i%4)*18);
            if(i==13)mouseUp(WM_LBUTTONDOWN,x+12*26,y,false);
            paint(out.dc);
            frames++;
            if(!backBuffer.pixels)throw runtime_error("Missing offscreen bitmap");
            auto src=static_cast<const BYTE*>(backBuffer.pixels)+4*(size_t(viewport.top)*w+viewport.left);
            auto check=[&](const BYTE* dst,int stride){
                for(int j=0;j<height;j++)
                    if(memcmp(src+4*w*j,dst+stride*j,4*width))return false;
                rows+=height;
                return true;
            };
            if(fallback){
                auto bytes=static_cast<const BYTE*>(out.bytes)+4*(size_t(viewport.top)*w+viewport.left);
                if(presenter.attached||!check(bytes,4*w))throw runtime_error("Incomplete fallback frame");
                continue;
            }
            require(presenter.error);
            if(!presenter.attached||!EqualRect(&viewport,&presenter.pane))throw runtime_error("Missing visual");
            ViewPresenter::Ptr<ID3D11Texture2D> submitted;
            require(presenter.chain->GetBuffer(1,IID_PPV_ARGS(&submitted)));
            if(!staging){
                D3D11_TEXTURE2D_DESC desc{};submitted->GetDesc(&desc);
                desc.BindFlags=desc.MiscFlags=0;desc.Usage=D3D11_USAGE_STAGING;desc.CPUAccessFlags=D3D11_CPU_ACCESS_READ;
                require(presenter.gpu->CreateTexture2D(&desc,nullptr,&staging));
            }
            auto& context=presenter.context;
            context->CopyResource(staging.Get(),submitted.Get());
            D3D11_MAPPED_SUBRESOURCE mapped{};
            require(context->Map(staging.Get(),0,D3D11_MAP_READ,0,&mapped));
            bool same=check(static_cast<const BYTE*>(mapped.pData),mapped.RowPitch);
            context->Unmap(staging.Get(),0);
            if(!same)throw runtime_error("Incomplete presented frame "+to_string(frames));
        }
    }
    if(job==Watching){
        if(!dashboard.manual||!dashboard.front.drawn)throw runtime_error("Missing live rotation");
        job=Idle;buttons();
    }
    act(ScanTab);GuideBitmap setup(w,h);paint(setup.dc);
    if(presenter.attached)throw runtime_error("Stale presentation on the Scan page");
    act(ReviewTab);paint(setup.dc);
    if(presenter.attached==fallback)throw runtime_error("Could not return to Review");
    return string("{\"ok\":true,\"camera_started\":false,\"flip_model\":")+(fallback?"false":"true")+
           ",\"frames\":"+to_string(frames)+",\"rows\":"+to_string(rows)+
            ",\"burst_frames\":"+to_string(burstFrames)+
           ",\"live_replay\":"+(saved.samples?"true":"false")+"}";
}
