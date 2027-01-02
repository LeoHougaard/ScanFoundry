// SPDX-License-Identifier: AGPL-3.0-or-later
#define EMBEDDED
#include "product.h"
#include "sensor.cpp"
#include <shellapi.h>
#include <commctrl.h>
#include "engine.hpp"
#include "mesh.hpp"
#include "reader.hpp"
#include "align.hpp"
#include "retrack.hpp"
#include "gauge.hpp"
#include "disc_pivot.hpp"
static void emit(string s);
#include "window.hpp"
#include "review_test.hpp"
#include "guide_test.hpp"
#include "plate_test.hpp"
#include "marker_test.hpp"
#include "stripe_test.hpp"
#include "optical_test.hpp"
#include "motion_test.hpp"
static void emit(string s){
    DWORD n=0;
    s+="\n";WriteFile(GetStdHandle(STD_OUTPUT_HANDLE),s.data(),DWORD(s.size()),&n,nullptr);
}
static void writeStudy(const void* bytes,size_t n){
    DWORD done;
    while(n){
        if(!WriteFile(GetStdHandle(STD_OUTPUT_HANDLE),bytes,DWORD(min<size_t>(n,65536)),&done,nullptr)||!done)
            throw runtime_error("Study pipe closed");
        n-=done;bytes=(const char*)bytes+done;
    }
}
static istringstream studyInput(){
    string bytes;char buf[32768];DWORD size;
    while(ReadFile(GetStdHandle(STD_INPUT_HANDLE),buf,sizeof(buf),&size,nullptr)&&size){
        if(bytes.size()+size>340000000)throw runtime_error("Study input too large");
        bytes.append(buf,size);
    }
    return istringstream(bytes,ios::in|ios::binary);
}
static void testMeshTopology(){
    // A diagonal through a cell must not join separate sheets.
    SurfaceNets net;Cloud points;
    float field[]={-1,1,1,1,1,1,1,-1};
    int cell=net.cube(field,P{},1,points);
    if(points.size()!=2||net.vertex(cell,0,0)==net.vertex(cell,0,6))
        throw runtime_error("Separated surface sheets");
    // Two squares meet at one vertex but have no shared edge.
    Mesh m;m.evidence.applied=true;
    m.points={{0,0,0},{2,0,0},{2,2,0},{0,2,0},{-2,0,0},{-2,-2,0},{0,-2,0}};
    m.faces={{0,1,2},{0,2,3},{0,4,5},{0,5,6}};
    m.countPieces();
    if(m.components!=2||m.points.size()!=8||m.faces.size()!=4||m.separatedFans!=1||m.boundary!=8)
        throw runtime_error("Touching open sheets");
    // A short boundary edge can collapse. Two separate thin walls cannot.
    Cloud v{{0,0,0},{.01f,0,0},{1,0,0},{1,1,0},{0,1,0}};
    cleanup::Faces f{{0,1,3},{1,2,3},{3,4,0}};
    if(cleanup::shortEdges(v,f,.2)!=1||f.size()!=2||abs(v[0][0]-.005f)>1.e-6)
        throw runtime_error("Short edge cleanup");
    v={{0,0,0},{1,0,0},{1,1,0},{0,0,.01f},{1,0,.01f},{1,1,.01f}};
    f={{0,1,2},{3,4,5}};
    if(cleanup::shortEdges(v,f,.2)||f.size()!=2)throw runtime_error("Thin wall separation");
    // Detached low rings only. Preserve the main surface, a raised part,
    // material over the sticker center and a disconnected arc.
    v.clear();
    for(int i=0;i<5;i++)for(int k=0;k<4;k++)
        v.emplace_back((k&1)&&i!=4?-2.f:2.f,(k&2)?-2.f:2.f,i==2?3.f:1.5f);
    v[12]={.1f,0,1.5f};
    vector<int> sizes{40,4,4,4,4};
    if(cleanup::removeTags(v,[](int i){return i/4;},0,sizes,{{0,0,0}},{},{0,0,1})!=1||
       sizes!=vector<int>{40,0,4,4,4})throw runtime_error("Marker ring isolation");
}
static string measureTurn(Capture& data){
    if(!data.samples)throw runtime_error("No registered points to measure");
    const auto& r=objects[data.object>=0?data.object:objectIndex("metal")];
    Mesh mesh;
    mesh.pitch=gridSpacing[r.grid];mesh.surfels=true;mesh.part=r.crop==3;mesh.small=r.crop==2;
    mesh.method=r.estimator;mesh.confidence=r.confidence;
    mesh.autoPlate=r.crop==4;mesh.evidence.mode=MeshEvidence::Adaptive;
    mesh.detail.enabled=r.detail;
    string diagnostic;
    try{
        mesh.build(data,r.crop!=0,r.support,false);
        diagnostic=gauge::check(data,&mesh.points,&mesh.faces,V{},62,"support").json({25,50,75});
    }catch(exception& e){
        diagnostic=gauge::check(data,nullptr,nullptr,V{},62,"support").json({25,50,75});
        diagnostic.pop_back();
        ostringstream error;error<<",\"mesh_error\":"<<quoted(e.what())<<"}";
        diagnostic+=error.str();
    }
    ostringstream out;
    out<<"{\"ok\":true,\"memory_only\":true,\"id\":\"\",\"block\":"<<diagnostic
       <<",\"triangles\":"<<mesh.faces.size()<<",\"boundary_edges\":"<<mesh.boundary
       <<","<<data.metrics()<<"}";
    return out.str();
}
int nativeMain(){
    Live s;s.cli=true;s.record=true;s.seconds=15;
    bool forceAuto=false,standard=false;
    for(int i=2;i<__argc;i++){
        string flag=__argv[i];
        auto param=[&]()->string{if(++i>=__argc)throw runtime_error("Missing value");return __argv[i];};
        if(flag=="--seconds")s.seconds=stoi(param());
        else if(flag=="--object"){
            s.data.object=objectIndex(param());
        }
        else if(flag=="--preset"){auto value=param();if(value!="parallel" && value!="alternate")throw runtime_error("Unknown preset");s.data.preset=value=="alternate"?2:1;}
        else if(flag=="--near")s.data.nearMM=stoi(param());
        else if(flag=="--far")s.data.farMM=stoi(param());
        else if(flag=="--preview")s.record=false;
        else if(flag=="--turntable")s.turntable=true;
        else if(flag=="--metal")s.data.metal=true;
        else if(flag=="--auto-surface")forceAuto=true;
        else if(flag=="--standard")standard=true;
        else if(flag=="--replay-data")s.replayData=true;
        else if(flag=="--measure-only")s.temporary=true;
        else if(flag=="--roi"){
            int x=stoi(param()),y=stoi(param()),u=stoi(param()),v=stoi(param());
            if(x<0 || u>640 || y<0 || v>512 || u<=x || v<=y)throw runtime_error("Bad ROI");
            s.roi={x,y,u-x,v-y};
        }else throw runtime_error("Unknown option");
    }
    if(s.seconds<1 || s.seconds>1800 || s.data.nearMM<200 || s.data.farMM>400 || s.data.nearMM>=s.data.farMM)throw runtime_error("Invalid duration or range");
    if(s.temporary&&s.replayData)throw runtime_error("Cannot save replay data with --measure-only");
    if(int(s.data.metal)+int(forceAuto)+int(standard)>1)
        throw runtime_error("Choose only one of --auto-surface, --metal or --standard.");
    bool legacy=s.data.object>=0&&objects[s.data.object].metal;
    // A measurement uses the original block crop. Only an explicit
    // material preset requests its legacy detector.
    if(s.temporary&&s.data.object<0)s.data.object=objectIndex("metal");
    if(s.data.object<0&&!s.data.metal&&!standard)s.data.object=objectIndex("general");
    s.data.metal|=legacy&&!standard&&!forceAuto;
    s.data.autoSurface=!standard&&!s.data.metal;
    capture(s);
    if(!s.failure.empty())throw runtime_error(s.failure);
    if(s.temporary){emit(measureTurn(s.data));return 0;}
    emit("{\"ok\":true,\"id\":\""+s.data.base.filename().string()+"\","+s.data.metrics()+"}");
    return 0;
}
int WINAPI WinMain(HINSTANCE instance,HINSTANCE,LPSTR,int){
    SetPriorityClass(GetCurrentProcess(),BELOW_NORMAL_PRIORITY_CLASS);
    cv::setNumThreads(3);
    wchar_t path[MAX_PATH];GetModuleFileNameW(nullptr,path,MAX_PATH);
    appDir=fs::path(path).parent_path();
    outputDir=appDir.parent_path()/"Exports"/"Inspire Fusion"/"Laser";
    stateDir=fs::path(_wgetenv(L"LOCALAPPDATA"))/"Inspire Fusion";
    try{
        if(__argc==2&&string(__argv[1])=="version"){
            emit(string("{\"ok\":true,")+desktop::identity+"}");return 0;
        }
        if(__argc==3&&string(__argv[1])=="test-launch"){
            Studio ui;ui.run(instance,true);emit(ui.orbitResult);return 0;
        }
        if(__argc>=3&&(string(__argv[1])=="test-orbit"||string(__argv[1])=="test-present"||
                        string(__argv[1])=="test-review"||string(__argv[1])=="test-edit")){
            Studio ui;ui.run(instance,true);emit(ui.orbitResult);return 0;
        }
        if(__argc>=2&&string(__argv[1])=="test-layout"){
            Studio ui;ui.run(instance,true);
            ostringstream info;
            info<<"{\"ok\":true,\"camera_started\":false,\"page\":"<<ui.page()
                <<",\"client_width\":"<<ui.w<<",\"view_width\":"<<ui.viewport.right-ui.viewport.left
                <<",\"drawer\":"<<(ui.advanced?"true":"false")<<",\"lasso\":"<<(ui.lasso.active?"true":"false")
                <<",\"base_available\":"<<(ui.baseFile.empty()?"false":"true")
                <<",\"settings_restored\":"<<(ui.restoredRecipe?"true":"false")
                <<",\"mesh_preset\":"<<quoted(ui.saved.samples?objects[ui.draft.object].id:"")<<"}";
            emit(info.str());
            writeStudy(ui.layoutBitmap.data(),ui.layoutBitmap.size());return 0;
        }
        if(__argc>=2&&string(__argv[1])=="test-guide"){
            auto [json,bmp]=guideReplay(appDir);emit(json);
            if(!bmp.empty())writeStudy(bmp.data(),bmp.size());
            return 0;
        }
        if(__argc==3&&string(__argv[1])=="test-measure"){
            Capture data=loadScan(__argv[2]);
            data.object=objectIndex("metal");data.base.clear();
            emit(measureTurn(data));return 0;
        }
        if(__argc>=3&&(string(__argv[1])=="points"||string(__argv[1])=="study-depth"||string(__argv[1])=="study-points")){
            bool study=string(__argv[1])=="study-depth",spaced=string(__argv[1])=="study-points",recorded=false;
            double distance=.5;bool dry=false,plate=false,part=false;
            auto evidence=MeshEvidence::Adaptive;
            for(int i=3;i<__argc;i++){
                string arg=__argv[i];
                if(arg=="--distance"&&i+1<__argc)distance=stod(__argv[++i]);
                else if(arg=="--evidence"&&i+1<__argc)evidence=MeshEvidence::parse(__argv[++i]);
                else if(arg=="--dry-run")dry=true;
                else if(arg=="--recorded-depth")recorded=true;
                else if(arg=="--keep-plate")plate=true;
                else if(arg=="--part")part=true;
                else throw runtime_error("Unknown point cloud option");
            }
            if(plate&&part)throw runtime_error("Choose --keep-plate or --part");
            Capture capture;
            if((study||spaced)&&string(__argv[2])=="-"){
                auto stream=studyInput();capture=readArchive(stream,"study.npz");
            }else capture=loadSource(__argv[2]);
            PartFocus focus;
            if(part){
                Coverage map;map.rebuild(capture);focus.detect(map);
                if(focus.mask.empty())throw runtime_error("No stable footprint. Omit --part.");
            }
            if(study){
                SpacedCloud cloud;
                SpacedCloud::Measurements hits;
                cloud.prepare(hits,capture,plate,part?&focus:nullptr,evidence,recorded,true);
                ostringstream h;
                h<<"{\"ok\":true,\"rows\":"<<cloud.eligible<<",\"depth_fit\":"<<cloud.depth.json()
                 <<",\"format\":\"index_u32 camera_xyz_f32 world_xyz_f32 weight_f32\"}";
                emit(h.str());
                struct Row {uint32_t id;P cam,world;float weight;};
                static_assert(sizeof(Row)==32);
                vector<Row> block;block.reserve(4096);
                for(int i=0;i<cloud.eligible;i++){
                    auto p=hits.samples[i];
                    block.push_back({uint32_t(hits.rows[i]),{p[0],p[1],p[2]},P(hits.world(i,capture,cloud.depth.aligned)),
                                     cloud.depth.ranges.adjusted?cloud.depth.ranges.weights[i]:1.f});
                    if(block.size()==4096||i+1==cloud.eligible){
                        writeStudy(block.data(),block.size()*sizeof(Row));block.clear();
                    }
                }
                return 0;
            }
            SpacedCloud cloud;cloud.build(capture,distance,plate,part?&focus:nullptr,evidence,recorded);
            if(!dry&&!spaced)cloud.write(capture,outputDir);
            ostringstream o;o<<"{\"ok\":true,\"distance_mm\":"<<distance<<",\"samples\":"<<capture.samples
                <<",\"plate_excluded\":"<<(cloud.plate?"true":"false")<<",\"eligible\":"<<cloud.eligible
                <<",\"input_samples\":"<<cloud.evidence.tested<<",\"retained_samples\":"<<cloud.eligible-cloud.depth.ranges.unsupported
                <<",\"blue_samples\":"<<cloud.evidence.verified<<",\"evidence\":"<<quoted(cloud.evidence.name())
                <<",\"remote_samples_removed\":"<<cloud.evidence.remoteSamples
                <<",\"evidence_applied\":"<<(cloud.evidence.applied?"true":"false")
                <<",\"evidence_note\":"<<quoted(cloud.evidence.reason)
                <<",\"depth_fit\":"<<cloud.depth.json()
                <<",\"main_part\":"<<(part?"true":"false")
                <<",\"cloud_kind\":\"spaced_points\""
                <<",\"weak_sites\":"<<cloud.weakSites<<",\"points\":"<<cloud.xyz.size()<<",\"cloud\":"<<quoted(cloud.file.string())<<"}";
            emit(o.str());
            if(spaced)writeStudy(cloud.xyz.data(),cloud.xyz.size()*sizeof(P));
            return 0;
        }
        if(__argc==4&&string(__argv[1])=="test-motion"){
            emit(motionTest(stoi(__argv[2]),stoi(__argv[3])));return 0;
        }
        if(__argc>=3&&string(__argv[1])=="block"){
            int recipe=-1;
            Alignment alignment;
            bool refineFrames=false,detail=false,fast=false,mainOnly=false,recorded=false,precisionMode=false;
            double width=0;
            bool legacyDiscs=false;
            vector<fs::path> additions;
            fs::path baseMarks,addedMarks;
            fs::path imported;
            string base="auto";
            array<double,3> nominal={25,50,75};
            double radius=62;
            for(int i=3;i<__argc;i++){
                string a=__argv[i];
                if(a=="--radius"&&i+1<__argc)radius=stod(__argv[++i]);
                else if(a=="--mesh"&&i+1<__argc)imported=__argv[++i];
                else if(a=="--add"&&i+1<__argc)additions.emplace_back(__argv[++i]);
                else if(a=="--picks"&&i+2<__argc){baseMarks=__argv[++i];addedMarks=__argv[++i];}
                else if(a=="--refine-alignment")alignment.tryRefine=true;
                else if(a=="--align-part")alignment.alignPart=true;
                else if(a=="--align-upright")alignment.upright=true;
                else if(a=="--refine-frames")refineFrames=true;
                else if(a=="--recorded-depth")recorded=true;
                else if(a=="--detail")detail=true;
                else if(a=="--precision")precisionMode=detail=true;
                else if(a=="--feature-mm"&&i+1<__argc)width=featureWidth(__argv[++i]);
                else if(a=="--fast")fast=true;
                else if(a=="--main")mainOnly=true;
                else if(a=="--legacy-6mm")legacyDiscs=true;
                else if(a=="--base"&&i+1<__argc)base=__argv[++i];
                else if(a=="--reconstruct"&&i+1<__argc)recipe=objectIndex(__argv[++i]);
                else if(a=="--nominal"&&i+3<__argc){
                    for(auto& n:nominal){
                        n=stod(__argv[++i]);
                        if(!(n>0&&isfinite(n)))throw runtime_error("Expected positive finite reference sizes");
                    }
                }else throw runtime_error("Unknown or incomplete block option");
            }
            if(recipe>=0&&!imported.empty())throw runtime_error("Choose a mesh or a reconstruction preset");
            if(precisionMode&&recorded)throw runtime_error("Precision needs multi-view depth.");
            if(width>0){
                if(recorded)throw runtime_error("A feature width requires multi-view depth.");
                detail=true;
            }
            if(recipe<0&&(refineFrames||detail||fast||mainOnly||recorded))throw runtime_error("Choose --reconstruct to adjust surface quality");
            if(detail&&fast)throw runtime_error("Choose --detail or --fast");
            if(alignment.tryRefine&&additions.empty())throw runtime_error("Use --refine-alignment with --add");
            if(alignment.alignPart&&additions.empty())throw runtime_error("Use --align-part with --add");
            if(alignment.upright&&additions.empty())throw runtime_error("Use --align-upright with --add");
            if(!baseMarks.empty()&&additions.size()!=1)throw runtime_error("Use --picks with one --add pass");
            if(!additions.empty()&&!imported.empty())throw runtime_error("Use --add with the scan or --reconstruct");
            if(legacyDiscs&&!imported.empty())throw runtime_error("Use --legacy-6mm with points or a fresh reconstruction");
            if(!(radius>=1&&radius<=250))throw runtime_error("Invalid measurement radius");
            Capture cap;
            if(string(__argv[2])=="-"){
                auto stream=studyInput();cap=readArchive(stream,"study.npz");
            }else cap=loadSource(__argv[2]);
            bool usedLegacy=legacyDiscs&&cap.markerModel==0;
            if(usedLegacy)recoverDiscPivot(cap);
            if(!additions.empty()){
                if(string(__argv[2])=="-")throw runtime_error("Use a base scan path for --add");
                set<fs::path> used{fs::canonical(__argv[2])};
                for(auto& a:additions){
                    auto path=fs::canonical(a);
                    if(!used.insert(path).second)throw runtime_error("Duplicate pass");
                    Capture extra=loadSource(path);
                    if(legacyDiscs&&extra.markerModel==0){recoverDiscPivot(extra);usedLegacy=true;}
                    alignment.append(cap,move(extra),baseMarks,addedMarks);
                }
            }
            if(legacyDiscs&&!usedLegacy)throw runtime_error("This scan already uses the newer marker model.");
            Mesh mesh;
            if(recipe>=0){
                const auto& r=objects[recipe];
                mesh.frameFit.enabled=refineFrames;
                mesh.depth.enabled=!recorded;
                mesh.detail.enabled=detail||(!fast&&r.detail);
                mesh.detail.precisionMode=precisionMode;
                mesh.detail.featureMM=width;
                mesh.mainOnly=mainOnly;
                mesh.pitch=gridSpacing[featureGrid(r.grid,width)];mesh.surfels=true;mesh.part=r.crop==3;mesh.small=r.crop==2;
                mesh.method=r.estimator;mesh.confidence=r.confidence;
                mesh.autoPlate=r.crop==4;mesh.evidence.mode=MeshEvidence::Adaptive;
                mesh.build(cap,r.crop!=0,r.support,false);
            }else if(!imported.empty())mesh=readMesh(imported);
            bool useMesh=recipe>=0||!imported.empty();
            auto report=gauge::check(cap,useMesh?&mesh.points:nullptr,useMesh?&mesh.faces:nullptr,V{},radius,base);
            string json=report.json(nominal);
            json.pop_back();json+=cap.markerGeometry()+"}";
            if(!additions.empty()){
                json.pop_back();
                json+=",\"passes\":"+to_string(1+additions.size())+",\"alignment_rms_mm\":"+to_string(alignment.rms)
                     +",\"part_overlap\":"+to_string(alignment.overlap)+alignment.checksJson()+"}";
            }
            if(recipe>=0){
                ostringstream tail;
                tail<<",\"in_memory_mesh\":{\"preset\":"<<quoted(objects[recipe].id)<<",\"triangles\":"<<mesh.faces.size()
                    <<",\"spacing_mm\":"<<mesh.pitch<<",\"volume_regions\":"<<mesh.regions<<",\"boundary_edges\":"<<mesh.boundary
                    <<",\"main_only\":"<<(mesh.mainOnly?"true":"false")<<",\"detached_triangles\":"<<mesh.detachedTriangles
                    <<",\"remote_samples_removed\":"<<mesh.evidence.remoteSamples
                    <<",\"marker_samples_removed\":"<<mesh.tagSamples
                    <<",\"detail\":"<<(mesh.detail.enabled?"true":"false")<<",\"detail_vertices\":"<<mesh.detail.adjusted
                    <<",\"precision\":"<<(mesh.detail.precisionMode?"true":"false")<<",\"repeat_vertices\":"<<mesh.detail.repeatVertices
                <<",\"feature_mm\":"<<mesh.detail.featureMM
                    <<",\"feature_applied\":"<<(mesh.detail.featureMM>0&&mesh.depth.ranges.localVertices?"true":"false")
                    <<",\"max_detail_shift_mm\":"<<mesh.detail.largest<<",\"depth_fit\":"<<mesh.depth.json()<<",\"frame_fit\":"<<mesh.frameFit.json()<<"}}";
                json.pop_back();json+=tail.str();
            }
            emit(json);return 0;
        }
        if(__argc==2&&string(__argv[1])=="objects"){
            ostringstream o;o<<"{\"ok\":true,\"objects\":[";
            for(int i=0;i<int(size(objects));i++){
                const auto& r=objects[i];
                if(i)o<<",";
                o<<"{\"id\":"<<quoted(r.id)<<",\"name\":"<<quoted(r.title)<<",\"hint\":"<<quoted(r.hint)
                 <<",\"scan_choice\":"<<(find(begin(scanChoices),end(scanChoices),i)!=end(scanChoices)?"true":"false")
                 <<",\"auto_surface\":"<<(r.metal?"false":"true")
                 <<",\"metal\":"<<(r.metal?"true":"false")<<",\"crop\":"<<quoted(r.crop==4?"auto":r.crop==0?"none":r.crop==3?"part":"plate")
                 <<",\"evidence\":\"adaptive\""
                 <<",\"detail\":"<<(r.detail?"true":"false")
                 <<",\"spacing_mm\":"<<gridSpacing[r.grid]<<",\"support\":"<<r.support
                 <<",\"estimator\":"<<quoted(estimatorNames[r.estimator])<<",\"confidence\":"<<r.confidence<<"}";
            }
            o<<"],\"feature_widths_mm\":[";
            for(int i=0;i<int(size(featureWidths));i++)o<<(i?",":"")<<featureWidths[i];
            o<<"]}";emit(o.str());return 0;
        }
        if((__argc==3 || (__argc==4&&string(__argv[3])=="--dashboard")) && string(__argv[1])=="snapshot"){
            Shared feed;Live b;string result;
            if(feed.read(b,result)!=1||feed.session!=__argv[2]||b.preview.empty())throw runtime_error("No live preview for that session");
            if(feed.session.find_first_not_of("_0123456789")!=string::npos)throw runtime_error("Invalid session");
            bool dashboard=__argc==4;
            if(dashboard&&(b.calibrate||!b.monitor||!b.monitor->stats.tick))throw runtime_error("No scan dashboard for that session");
            auto path=stateDir/(dashboard?"dashboard.bmp":"preview.bmp");
            auto tmp=stateDir/(stamp()+".bmp");
            ensureSpace(stateDir,dashboard?4200000:1500000);
            BITMAPINFOHEADER bi{};bi.biSize=sizeof(bi);bi.biWidth=640;bi.biHeight=-512;bi.biPlanes=1;bi.biBitCount=32;
            BITMAPFILEHEADER bf{};bf.bfType=0x4d42;bf.bfOffBits=sizeof(bi)+sizeof(bf);bf.bfSize=bf.bfOffBits+640*512*4;
            ofstream out(tmp,ios::binary);out.exceptions(ios::badbit|ios::failbit);
            if(dashboard){
                GuideBitmap view(1280,800);view.paint(b);auto bmp=view.bitmap();
                out.write(bmp.data(),bmp.size());
            }else{
                out.write((char*)&bf,sizeof(bf));out.write((char*)&bi,sizeof(bi));
                out.write((char*)b.preview.data,640*512*4);
            }
            out.close();
            if(!MoveFileExW(tmp.c_str(),path.c_str(),MOVEFILE_REPLACE_EXISTING)){
                fs::remove(tmp);throw runtime_error("Preview file busy");
            }
            ostringstream msg;msg<<"{\"ok\":true,\"session\":"<<quoted(feed.session)<<",\"image\":"<<quoted(path.string());
            if(b.monitor&&b.monitor->stats.tick){
                auto& data=b.monitor->stats;
                msg<<",\"distance\":"<<data.range.json()<<",\"blue_cells\":"<<data.blue<<",\"observed_cells\":"<<data.seen
                   <<",\"auto_surface\":"<<(data.autoSurface?"true":"false")
                   <<",\"preview_refined_points\":"<<data.adjusted
                   <<",\"view_sweep\":"<<data.sweep.json()
                   <<",\"preview_age_ms\":"<<GetTickCount64()-data.tick;
            }
            msg<<"}";
            emit(msg.str());return 0;
        }
        if(__argc==3&&string(__argv[1])=="test-poses"){
            emit(retrack(__argv[2],false,true));return 0;
        }
        if((__argc==3||(__argc==4&&(string(__argv[3])=="--save"||string(__argv[3])=="--poses")))&&string(__argv[1])=="retrack"){
            bool poses=__argc==4&&string(__argv[3])=="--poses";
            if(poses&&string(__argv[2])=="-"){
                auto in=studyInput();
                emit(retrackStream(in,false,false,true));return 0;
            }
            emit(retrack(__argv[2],__argc==4&&!poses,false,poses));return 0;
        }
        if((__argc==2||__argc==3)&&string(__argv[1])=="test-live-surface"){
            if(__argc==2)emit(testLiveSurface());
            else{auto scan=loadSource(__argv[2]);emit(testLiveSurface(&scan));}
            return 0;
        }
        if(__argc==4&&string(__argv[1])=="test-coverage"){
            int batch=stoi(__argv[3]);if(batch<1||batch>1000)throw runtime_error("Invalid batch size");
            emit(Coverage::validate(loadScan(__argv[2]),batch));return 0;
        }
        if(__argc==3&&string(__argv[1])=="coverage"){
            Capture c=loadSource(__argv[2]);Coverage map;
            double begin=nowSec();
            map.rebuild(c);
            emit("{\"ok\":true,\"frames\":"+to_string(c.frames.size())+",\"samples\":"+to_string(c.samples)+
                 ",\"elapsed_s\":"+to_string(nowSec()-begin)+","+map.metrics()+"}");
            return 0;
        }
        if(__argc==2 && string(__argv[1])=="test-share"){
            Shared source,view;Live a,b;string result;
            source.test=view.test=true;
            source.begin("test",true,1,60);
            a.preview=cv::Mat(512,640,CV_8UC4,cv::Scalar(93,50,20,255));
            auto cloud=make_shared<guide::View>();cloud->stats.range.mm=268;
            cloud->append({9,8,302},{255,151,45,255},false);
            a.monitor=cloud;
            source.sync(a,true);
            if(view.read(b,result,1)!=1||b.preview.empty()||b.preview.data[0]!=93)throw runtime_error("Preview transfer");
            if(!b.monitor||b.monitor->stats.range.mm!=268||b.monitor->dots.size()!=1||
               b.monitor->dots.front().z!=302||b.monitor->dots.front().b!=255)throw runtime_error("3D feed transfer");
            source.sync(a);if(!a.record)throw runtime_error("Record command");
            view.read(b,result,2);source.sync(a);if(a.record)throw runtime_error("Pause command");
            view.read(b,result,3);source.sync(a);if(!a.stop)throw runtime_error("Stop command");
            a.data.base="Laser_123";source.sync(a,false,true);
            if(view.read(b,result)!=2||result!="Laser_123")throw runtime_error("Saved session");
            emit("{\"ok\":true}");return 0;
        }
        if(__argc==2 && string(__argv[1])=="test-table"){
            mt19937 gen(19);normal_distribution<double> noise(0,.09);
            V c(11,4,305),n=cv::normalize(V(.01,.68,-.75));
            V x=cv::normalize(n.cross(V(0,1,0))),y=n.cross(x);
            vector<Observation> all;
            for(int i=0;i<3600;i++){
                double t=i/30.;Observation o{t,{},Cloud(45)};
                for(int j=0;j<14;j++){
                    double a=j*.449+.054*t,r=39+((j*13)%32);
                    if((j+i/500)%14>=(i>900&&i<1500?3:8))continue;
                    o.dots.push_back(c+r*(cos(a)*x+sin(a)*y)+V(noise(gen),noise(gen),noise(gen)));
                }
                all.push_back(move(o));
            }
            TableFit fit;Capture cap;
            if(!fit.refine(all,cap)||cap.gap>2||length(fit.center-c)>.1)throw runtime_error("Turntable regression");
            emit("{\"ok\":true,\"gap\":"+to_string(cap.gap)+",\"axis_error_mm\":"+to_string(length(fit.center-c))+"}");
            return 0;
        }
        if(__argc>=3 && (string(__argv[1])=="mesh"||string(__argv[1])=="study")){
            bool study=string(__argv[1])=="study",dryRun=false;
            bool piped=study&&string(__argv[2])=="-";
            Capture cap;
            if(piped){
                auto input=studyInput();
                cap=readArchive(input,"study.npz");
            }else cap=loadSource(__argv[2]);
            Mesh mesh;bool cut=false,explicitWeight=false,detail=false,fast=false;float support=2;
            bool pitchChosen=false;
            // Files made before the preset field existed open as Everyday
            // part in Studio. Match that choice for offline reconstructions.
            int recipe=cap.object>=0?cap.object:objectIndex("general");
            for(int i=3;i+1<__argc;i++)if(string(__argv[i])=="--object")recipe=objectIndex(__argv[i+1]);
            if(recipe>=0){
                auto &r=objects[recipe];cut=r.crop!=0;mesh.part=r.crop==3;
                mesh.autoPlate=r.crop==4;mesh.evidence.mode=MeshEvidence::Adaptive;
                mesh.pitch=gridSpacing[r.grid];support=r.support;mesh.surfels=true;
                mesh.method=r.estimator;mesh.confidence=r.confidence;
            }
            Alignment fit;int passes=1;set<fs::path> used;bool legacyDiscs=false;
            for(int i=3;i<__argc;i++){
                if(string(__argv[i])=="--refine-alignment")fit.tryRefine=true;
                if(string(__argv[i])=="--align-part")fit.alignPart=true;
                if(string(__argv[i])=="--align-upright")fit.upright=true;
                if(string(__argv[i])=="--legacy-6mm")legacyDiscs=true;
            }
            bool usedLegacy=legacyDiscs&&cap.markerModel==0;
            if(usedLegacy)recoverDiscPivot(cap);
            if(!piped)used.insert(fs::canonical(__argv[2]));
            fs::path basePicks,passPicks;
            for(int i=3;i<__argc;i++){
                string opt=__argv[i];
                if(opt=="--object"&&i+1<__argc)i++;
                else if(opt=="--refine-alignment"||opt=="--align-part"||opt=="--align-upright"||opt=="--legacy-6mm")continue;
                else if(opt=="--dry-run")dryRun=true;
                else if(opt=="--refine-frames")mesh.frameFit.enabled=true;
                else if(opt=="--recorded-depth")mesh.depth.enabled=false;
                else if(opt=="--detail")detail=true;
                else if(opt=="--precision")mesh.detail.precisionMode=detail=true;
                else if(opt=="--fast")fast=true;
                else if(opt=="--cut"){cut=true;mesh.autoPlate=false;mesh.part=false;}
                else if(opt=="--part"){cut=true;mesh.autoPlate=false;mesh.part=true;}
                else if(opt=="--full-scene"){cut=mesh.autoPlate=mesh.part=mesh.small=false;}
                else if(opt=="--evidence"&&i+1<__argc)mesh.evidence.mode=MeshEvidence::parse(__argv[++i]);
                else if(opt=="--main")mesh.mainOnly=true;
                else if(opt=="--surfels")mesh.surfels=true;
                else if(opt=="--rays"){mesh.surfels=false;mesh.method=0;mesh.confidence=0;}
                else if(opt=="--estimator"&&i+1<__argc){
                    string name=__argv[++i];mesh.surfels=true;
                    if(name=="standard")mesh.method=0;
                    else if(name=="robust")mesh.method=1;
                    else if(name=="incidence")mesh.method=2;
                    else if(name=="balanced")mesh.method=3;
                    else throw runtime_error("Expected standard, robust, incidence or balanced");
                    if(!explicitWeight)mesh.confidence=mesh.method==3?1.:0.;
                }
                else if(opt=="--confidence"&&i+1<__argc){
                    mesh.confidence=stod(__argv[++i]);mesh.surfels=true;explicitWeight=true;
                    if(!(mesh.confidence>=0&&mesh.confidence<=1))throw runtime_error("Confidence weight must be 0 to 1.");
                }
                else if(opt=="--repeat"&&i+1<__argc)mesh.repeat=__argv[++i];
                else if(opt=="--picks"&&i+2<__argc){basePicks=__argv[++i];passPicks=__argv[++i];cut=true;mesh.autoPlate=false;}
                else if(opt=="--add"&&i+1<__argc){
                    auto path=fs::canonical(__argv[++i]);
                    if(!used.insert(path).second)throw runtime_error("Duplicate pass");
                    Capture extra=loadSource(path);
                    if(legacyDiscs&&extra.markerModel==0){recoverDiscPivot(extra);usedLegacy=true;}
                    fit.append(cap,move(extra),basePicks,passPicks);passes++;
                    basePicks.clear();passPicks.clear();
                }
                else if(opt=="--small"){cut=true;mesh.autoPlate=false;mesh.small=true;mesh.part=false;}
                else if(opt=="--support" && i+1<__argc)support=stof(__argv[++i]);
                else if(opt=="--pitch" && i+1<__argc){mesh.pitch=stod(__argv[++i]);pitchChosen=true;}
                else if(opt=="--feature-mm"&&i+1<__argc)mesh.detail.featureMM=featureWidth(__argv[++i]);
                else if(study&&opt=="--fixed-fit"&&i+1<__argc){
                    string value=__argv[++i];
                    if(value=="broad")mesh.detail.studyScale=SurfaceDetail::Broad;
                    else if(value=="middle")mesh.detail.studyScale=SurfaceDetail::Middle;
                    else if(value=="narrow")mesh.detail.studyScale=SurfaceDetail::Narrow;
                    else throw runtime_error("Expected broad, middle or narrow.");
                    detail=true;
                }
                else throw runtime_error("Unknown mesh option");
            }
            if(legacyDiscs&&!usedLegacy)throw runtime_error("This scan already uses the newer marker model.");
            if(!(mesh.pitch>=.08 && mesh.pitch<=3 && support>=.1 && support<=100))throw runtime_error("Invalid spacing or support");
            if(!basePicks.empty())throw runtime_error("Expected --add after landmark files");
            if(fit.tryRefine&&passes<2)throw runtime_error("Use --refine-alignment with --add");
            if(fit.alignPart&&passes<2)throw runtime_error("Use --align-part with --add");
            if(fit.upright&&passes<2)throw runtime_error("Use --align-upright with --add");
            if(mesh.detail.precisionMode&&(!mesh.surfels||!mesh.depth.enabled||mesh.evidence.mode==MeshEvidence::All))
                throw runtime_error("Precision needs surface fitting with multi-view depth and Adaptive or Blue evidence.");
            if(mesh.detail.featureMM>0){
                if(fast||!mesh.surfels||!mesh.depth.enabled||mesh.evidence.mode==MeshEvidence::All)
                    throw runtime_error("A feature width requires Fine detail with multi-view depth and Adaptive or Blue evidence.");
                if(pitchChosen&&mesh.pitch*2>mesh.detail.featureMM)
                    throw runtime_error("Choose a grid pitch no larger than half the feature width.");
                if(!pitchChosen)mesh.pitch=gridSpacing[featureGrid(objects[recipe].grid,mesh.detail.featureMM)];
                detail=true;
            }
            if(detail&&fast)throw runtime_error("Choose --detail or --fast");
            mesh.detail.enabled=detail||(!fast&&mesh.surfels&&recipe>=0&&objects[recipe].detail);
            mesh.build(cap,cut,support,!study&&!dryRun);
            ostringstream out;out<<"{\"ok\":true,\"mesh\":"<<quoted(mesh.file.string())<<",\"gpu\":"<<quoted(mesh.gpu)<<",\"spacing_mm\":"<<mesh.pitch<<",\"triangles\":"<<mesh.faces.size()
                <<",\"passes\":"<<passes<<",\"matched\":"<<fit.matched<<",\"alignment_rms_mm\":"<<fit.rms<<",\"part_overlap\":"<<fit.overlap<<fit.checksJson()
                <<cap.markerGeometry()<<",\"boundary_edges\":"<<mesh.boundary<<",\"nonmanifold_edges\":"<<mesh.nonmanifold
                <<",\"discarded_triangles\":"<<mesh.discarded
                <<",\"main_only\":"<<(mesh.mainOnly?"true":"false")<<",\"detached_triangles\":"<<mesh.detachedTriangles
                <<",\"tiny_islands_removed\":"<<mesh.removedIslands
                <<",\"marker_rings_removed\":"<<mesh.removedTags
                <<",\"remote_samples_removed\":"<<mesh.evidence.remoteSamples
                <<",\"marker_samples_removed\":"<<mesh.tagSamples
                <<",\"short_edges_merged\":"<<mesh.shortEdges<<",\"separated_fans\":"<<mesh.separatedFans
                <<",\"object\":"<<quoted(recipe<0?"custom":objects[recipe].id)<<",\"support\":"<<support<<",\"volume_slabs\":"<<mesh.slabs
                <<",\"volume_regions\":"<<mesh.regions
                <<",\"estimator\":"<<quoted(!mesh.surfels?"rays":estimatorNames[mesh.method])
                <<",\"evidence\":"<<quoted(mesh.evidence.name())<<",\"evidence_applied\":"<<(mesh.evidence.applied?"true":"false")
                <<",\"evidence_note\":"<<quoted(mesh.evidence.reason)<<",\"blue_samples\":"<<mesh.evidence.verified
                <<",\"plate_excluded\":"<<(mesh.removedPlate?"true":"false")<<",\"auto_plate\":"<<(mesh.autoPlate?"true":"false")
                <<",\"confidence\":"<<mesh.confidence<<",\"repeat\":"<<quoted(mesh.repeat)<<",\"input_samples\":"<<mesh.inputSamples<<",\"retained_samples\":"<<mesh.confirmedSamples
                <<",\"detail\":"<<(mesh.detail.enabled?"true":"false")<<",\"detail_vertices\":"<<mesh.detail.adjusted<<",\"max_detail_shift_mm\":"<<mesh.detail.largest
                <<",\"precision\":"<<(mesh.detail.precisionMode?"true":"false")<<",\"repeat_vertices\":"<<mesh.detail.repeatVertices
                <<",\"feature_mm\":"<<mesh.detail.featureMM
                <<",\"feature_applied\":"<<(mesh.detail.featureMM>0&&mesh.depth.ranges.localVertices?"true":"false")
                <<",\"depth_fit\":"<<mesh.depth.json()<<",\"frame_fit\":"<<mesh.frameFit.json()<<",\"components\":"<<mesh.components<<",\"largest_percent\":"<<mesh.largestPct<<"}";
            emit(out.str());
            if(study){
                uint32_t count=uint32_t(mesh.points.size());
                writeStudy(&count,4);writeStudy(mesh.points.data(),count*sizeof(P));writeStudy(mesh.faces.data(),mesh.faces.size()*sizeof(cv::Vec3i));
            }
            return 0;
        }
        if(__argc>1 && string(__argv[1])=="scan")return nativeMain();
        if(__argc>=3 && string(__argv[1])=="replay"){
            ifstream in(__argv[2],ios::binary);
            Stereo proc(appDir);
            bool geometry=false;
            int budget=0,priorityFrames=0,recovered=0,sensitive=0;
            vector<Observation> observations;
            for(int i=3;i<__argc;i++){
                string arg=__argv[i];
                if(arg=="--metal")proc.metal=true;
                else if(arg=="--auto-surface")proc.autoSurface=true;
                else if(arg=="--plate")proc.calibrating=true;
                else if(arg=="--targets")proc.compareTargets=true;
                else if(arg=="--serial"||arg=="serial")proc.concurrent=false;
                else if(arg=="--original-stripes")proc.preciseStripes=false;
                else if(arg=="--recover-faint")proc.faintReturns=true;
                else if(arg=="--geometry")geometry=true;
                else if(arg=="--part-budget")budget=2;
                else if(arg=="--auto-budget")budget=3;
                else if(arg=="--uniform-budget")budget=1;
                else throw runtime_error("Unknown replay option");
            }
            if(proc.autoSurface&&(proc.metal||proc.faintReturns||proc.calibrating||!proc.preciseStripes))
                throw runtime_error("Automatic surface detection needs refined stereo images without a forced detector.");
            if(proc.faintReturns&&(!proc.metal||proc.calibrating||!proc.preciseStripes))
                throw runtime_error("Faint recovery requires metal detection and refined stripe centres.");
            if(proc.calibrating&&(proc.compareTargets||budget))
                throw runtime_error("Plate replay needs the original samples and no tracking targets");
            ostringstream pairs;pairs<<setprecision(11);
            vector<double> diameters;int correctedTargets=0;
            int received=0,markers=0,points=0,lines=0,boards=0;
            uint32_t n;
            double start=nowSec();
            while(in.read((char*)&n,4)){
                if(n>6000000||n<200)throw runtime_error("Invalid packet length");
                vector<unsigned char> jpeg(n);
                if(!in.read((char*)jpeg.data(),n))throw runtime_error("Short input");
                if(++received<=10)continue;
                auto s=proc.process(jpeg,false);
                recovered+=s.recovered;
                sensitive+=s.sensitive;
                if(budget)priorityFrames+=sampleFrame(s.xyz,s.markers,budget==2,budget==3);
                if(proc.calibrating&&plate::measure(proc,s).reason.empty())boards++;
                if(proc.compareTargets){
                    diameters.insert(diameters.end(),s.measuredDiameters.begin(),s.measuredDiameters.end());
                    correctedTargets+=s.correctedTargets;
                    if(markers+int(s.targetPairs.size())>100000||proc.processed>20000)
                        throw runtime_error("Marker comparison is limited to short replays");
                    if(proc.processed>1)pairs<<",";
                    pairs<<"[";
                    for(size_t i=0;i<s.targetPairs.size();i++){
                        if(i)pairs<<",";
                        pairs<<"[";
                        for(int j=0;j<8;j++)pairs<<(j?",":"")<<s.targetPairs[i][j];
                        pairs<<"]";
                    }
                    pairs<<"]";
                }
                markers+=int(s.markers.size());points+=int(s.xyz.size());lines=max(lines,s.lines);
                if(geometry){
                    if(points>10000000||markers>100000||observations.size()>=2500)
                        throw runtime_error("Stereo geometry replay is limited to short recordings");
                    observations.push_back({double(received-1),move(s.markers),move(s.xyz)});
                }
            }
            if(!proc.processed)throw runtime_error("No stereo frames");
            ostringstream o;o<<"{\"ok\":true,\"processed\":"<<proc.processed<<",\"peak_lines\":"<<lines
                <<",\"markers\":"<<markers<<",\"samples\":"<<points<<",\"plate_frames\":"<<boards<<",\"fps\":"<<proc.processed/(nowSec()-start);
            if(proc.compareTargets){
                o<<",\"target_pairs\":["<<pairs.str()<<"],\"corrected_targets\":"<<correctedTargets
                 <<",\"measured_targets\":"<<diameters.size();
                if(!diameters.empty())o<<",\"disc_diameter_mm\":["<<gauge::quantile(diameters,.1)
                    <<","<<gauge::quantile(diameters,.5)<<","<<gauge::quantile(diameters,.9)<<"]";
            }
            o<<",\"auto_surface\":"<<(proc.autoSurface?"true":"false")
             <<",\"sensitive_before_sampling\":"<<sensitive
             <<",\"faint_recovery\":"<<((proc.faintReturns||proc.autoSurface)?"true":"false")
             <<",\"extra_before_sampling\":"<<recovered;
            if(budget)o<<",\"part_priority_frames\":"<<priorityFrames;
            o<<"}";
            emit(o.str());
            if(geometry){
                // Same layout as the view journal. JPEG bursts have packet
                // indices, not synchronized timestamps, so use a distinct tag.
                writeStudy("IFR1",4);
                for(auto& obs:observations){
                    uint32_t sizes[2]={uint32_t(obs.dots.size()),uint32_t(obs.points.size())};
                    writeStudy(&obs.time,8);writeStudy(sizes,8);
                    writeStudy(obs.dots.data(),obs.dots.size()*sizeof(V));
                    writeStudy(obs.points.data(),obs.points.size()*sizeof(P));
                }
            }
            return 0;
        }
        if(__argc==1||(__argc==2&&string(__argv[1])=="open"))
            return Studio().run(instance,false);
        if((__argc==3||(__argc==4&&string(__argv[3])=="--mesh"))&&string(__argv[1])=="view"){
            int count=0;
            auto args=CommandLineToArgvW(GetCommandLineW(),&count);
            if(!args||count<3)throw runtime_error("Expected a scan path.");
            fs::path file=args[2];LocalFree(args);
            return Studio().run(instance,false,desktop::Request::view(file,__argc==4));
        }
        if(string(__argv[1])=="test-plate"){emit(plate::testRoutine(appDir));return 0;}
        if(string(__argv[1])=="test-targets"){emit(target::test(appDir));return 0;}
        if(string(__argv[1])=="test-stripes"){emit(stripe::test(appDir));return 0;}
        if(string(__argv[1])=="test-object"){
            if(__argc<6||__argc>7||(__argc==7&&string(__argv[6])!="--stages"))
                throw runtime_error("Expected frame count, seed, angle, material and optional --stages");
            emit(optical::test(appDir,stoi(__argv[2]),stoi(__argv[3]),stod(__argv[4]),__argv[5],__argc==7));
            return 0;
        }
        if(__argc==2&&string(__argv[1])=="calibrate")
            return Studio().run(instance,false,{desktop::Action::Calibrate});
        if(string(__argv[1])=="check"){
            testDiscontinuity();
            testMeshTopology();
            Stereo processor(appDir);
            processor.profile=Correction::read(appDir,stateDir);
            CL cl;cl.init();
            Studio ui;ui.run(instance,true);
            auto available=availableSpace(outputDir);
            ostringstream o;o<<"{\"ok\":true,"<<desktop::identity<<",\"engine\":\"C++\",\"gpu\":"<<quoted(cl.gpu)
                <<",\"opencv\":\""<<CV_VERSION<<"\",\"desktop\":true,\"calibration\":true,\"profile\":"<<quoted(processor.profile.id)
                <<",\"scale\":"<<processor.profile.scale<<",\"spacemouse_registered\":"<<(ui.puck.registered?"true":"false")
                <<",\"spacemouse_connected\":"<<(ui.puck.connected?"true":"false")
                <<",\"spacemouse_kmj_mice\":"<<ui.puck.wheel.virtualMice.size()
                <<",\"mouse_raw_registered\":"<<(ui.puck.wheel.registered?"true":"false")
                <<",\"spacemouse_wheel_filter\":"<<(ui.puck.wheel.active(ui.puck.nativeAxes())?"true":"false")
                <<",\"available_bytes\":"<<available<<",\"reserve_bytes\":"<<freeReserve
                <<",\"capture_shortfall_bytes\":"<<spaceShortfall(available,captureBudget)
                <<",\"desktop_capture_shortfall_bytes\":"<<spaceShortfall(available,captureBudget,StorageUse::Desktop)
                <<",\"capture_budget_bytes\":"<<captureBudget
                <<",\"live_dashboard\":true,\"memory_review\":true}";
            emit(o.str());return 0;
        }
        throw runtime_error("Expected check, scan or mesh");
    }catch(exception &e){ostringstream o;o<<"{\"ok\":false,\"error\":"<<quoted(e.what())<<"}";emit(o.str());return 1;}
}
