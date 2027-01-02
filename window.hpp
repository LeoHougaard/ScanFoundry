// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include <windowsx.h>
#include <commdlg.h>
#include <dwmapi.h>
#include "render.hpp"
#include "ply.hpp"
#include "review.hpp"
#include "navigation.hpp"
#include "lasso.hpp"
#include "gauge.hpp"
#include "dashboard.hpp"
#include "point_light.hpp"
#include "presentation.hpp"
#include "guide_bitmap.hpp"
#include "desktop_start.hpp"

struct Studio {
    enum {Preset=101,Table,Preview,Record,Stop,Load,Crop,Pitch,Build,Folder,Reset,Add,Fusion,Repeat,ObjectMenu,Heat,Calibrate,BlockCheck,
        ScanTab,ReviewTab,Options,ShowPoints,ShowMesh,Spacing,IncludePlate,ExportPoints,Evidence,SavePicks,
        Restore,Revert,Support,FitMethod,Weight,SlotA,SlotB,OpenBase,Feature,Lasso,RemoveSelected,UndoCut,Card0,Last=Card0+int(size(scanChoices))-1};
    enum Wizard {Off,Prepare,Guiding,Review,BlockReview};
    Wizard wizard=Off;
    plate::Routine resumePlate;
    string activeId="factory";
    void refreshProfile(){
        try{activeId=Correction::read(appDir,stateDir).id;}
        catch(...){activeId="invalid";}
    }
    enum Job {Idle,Camera,Meshing,Loading,Watching,Adding,Viewing,Measuring,Saving,Sampling,WritingPoints,WritingMesh};
    gauge::Result measurement;
    bool measureMesh=false;
    int scanObject=0;
    Alignment alignment;
    set<fs::path> sources;
    vector<fs::path> additions;
    Shared feed;
    bool originalTable=true,originalAlt=false;
    HWND win{};
    HFONT body{},title{},small{};
    float dpi=1,baseDpi=1;
    bool fullscreen=false;
    WINDOWPLACEMENT restored{sizeof(WINDOWPLACEMENT)};
    void toggleFull(){
        if(!fullscreen){
            MONITORINFO m{sizeof(MONITORINFO)};
            if(!GetMonitorInfoW(MonitorFromWindow(win,MONITOR_DEFAULTTONEAREST),&m)||!GetWindowPlacement(win,&restored))return;
            fullscreen=true;
            auto r=m.rcMonitor;
            SetWindowLongPtrW(win,GWL_STYLE,(GetWindowLongPtrW(win,GWL_STYLE)&~(WS_OVERLAPPEDWINDOW|WS_MAXIMIZE))|WS_POPUP);
            SetWindowPos(win,HWND_TOP,r.left,r.top,r.right-r.left,r.bottom-r.top,SWP_FRAMECHANGED);
        }else{
            fullscreen=false;
            SetWindowLongPtrW(win,GWL_STYLE,(GetWindowLongPtrW(win,GWL_STYLE)&~WS_POPUP)|WS_OVERLAPPEDWINDOW);
            SetWindowPlacement(win,&restored);
            SetWindowPos(win,nullptr,0,0,0,0,SWP_FRAMECHANGED|SWP_NOSIZE|SWP_NOMOVE|SWP_NOZORDER);
        }
    }
    int w=0,h=0,side=0;
    COLORREF bg=RGB(10,10,12),panel=RGB(20,20,23),fg=RGB(237,244,250),
             quiet=RGB(166,167,174),accent=RGB(106,172,255);
    Job job=Idle;
    bool closing=false,table=false,alt=false,drag=false;
    bool pickOnRelease=false;
    UINT dragButton=0;
    bool heat=true,previewOnly=false,unsaved=false,offlineTest=false;
    bool discardOK()const{
        if(!lasso.history.empty()&&!offlineTest&&MessageBoxW(win,L"Leave this edited scan? Only the original recording and exported files will remain.",
            L"Unsaved cleanup",MB_YESNO|MB_DEFBUTTON2|MB_ICONWARNING)!=IDYES)return false;
        return !unsaved||MessageBoxW(win,L"This scan is only in memory. Discard it? Choose No to keep working or use Save scan.",
            L"Unsaved scan",MB_YESNO|MB_DEFBUTTON2|MB_ICONWARNING)==IDYES;
    }
    V evidenceCenter{};
    uint64_t storageGap=0;
    void updateSpace(uint64_t available){
        previewOnly=spaceShortfall(available,5000,StorageUse::Desktop)>0;
        storageGap=spaceShortfall(available,captureBudget,StorageUse::Desktop);
    }
    void checkSpace(){
        try{updateSpace(availableSpace(outputDir));}
        catch(const fs::filesystem_error&){updateSpace(0);}
    }
    ScanLasso lasso;
    Cloud colored;
    bool canCut()const{return !setupPage&&wizard==Off&&job==Idle&&saved.samples&&(heat||fused);}
    void editCloud(bool restore){
        if(!canCut()||dragButton)return;
        if(restore?lasso.history.empty():!lasso.selected())return;
        if(!offlineTest&&(!picks.empty()||!other.picks.empty())&&
            MessageBoxW(win,L"Editing the cloud clears mesh landmark picks. Continue?",L"Clear landmarks",
                        MB_YESNO|MB_DEFBUTTON2|MB_ICONWARNING)!=IDYES)return;
        int removed=0;
        if(restore)lasso.undo(saved);
        else removed=lasso.erase(saved,camera,evidenceCenter);
        lasso.clear();
        if(restore||removed){
            auto old=camera;
            live->coverage.rebuild(saved);
            display();camera=old;scene.release();
        }
        note=restore?"Deletion undone":removed?to_string(removed)+" samples removed":"No samples inside the loop";
        buttons();InvalidateRect(win,nullptr,FALSE);
    }
    vector<cv::Vec4b> colors;
    vector<uchar> anchors;
    string coverageNote;
    void choose(int id){
        scanObject=id;note=objects[id].hint;
    }
    int px=0,py=0;
    View3D camera;
    M homeRotation=M::eye();
    V homeUp{0,-1,0};
    Dashboard dashboard;
    string layoutBitmap;
    bool scanLayout=false;
    bool inScan()const{
        return (job==Camera||job==Watching)&&wizard==Off&&!live->calibrate;
    }
    bool hasView()const{
        return inScan()?dashboard.centered:job==Idle&&wizard==Off&&!setupPage&&!view.empty();
    }
    View3D& navigation(){
        if(inScan()){dashboard.manual=true;return dashboard.camera;}
        return camera;
    }
    SpaceMouse puck;
    double lastPuckMotion=0;
    bool navigating=false;
    string note;
    string label="Camera offline";
    unique_ptr<Live> live=make_unique<Live>();
    Capture saved;
    thread worker;
    Cloud view;
    Cloud solid;
    MeshDisplay renderer;
    ReliefLight relief;
    bool reliefOn=false;
    bool hardwareFrame=false,triangleFrame=false,edgeProfile=false;
    optional<View3D> lastVisible;
    V meshCenter{};
    cv::Mat zbuffer;
    Points picks;
    fs::path firstFile,nextFile,baseFile;
    // A preview is a finished mesh in RAM. Saving writes exactly the
    // triangles being inspected, without another fusion or coordinate round trip.
    Mesh current;
    const vector<cv::Vec3i>& faces=current.faces;
    MeshRecipe draft,builtWith,captureDefaults;
    MeshAlternative other;
    optional<MeshRecipe> restoredRecipe;
    string settingsNotice;
    bool showingB=false;
    bool currentMesh()const{return !faces.empty()&&saved.samples&&draft==builtWith;}
    bool changed()const{return !faces.empty()&&saved.samples&&!currentMesh();}
    bool cached()const{return other.available()&&draft==other.recipe;}
    bool replacesPicks()const{return changed()&&!cached()&&!other.picks.empty();}
    string previewTitle()const{
        return string(showingB?"B   /   ":"A   /   ")+builtWith.title()+"   /   "+plate::fmt(current.pitch,2)+" mm";
    }
    bool previewOnLoad=false,exported=false;
    string meshSummary()const{
        ostringstream msg;
        msg<<previewTitle()<<"   /   "<<faces.size()<<" triangles   /   "<<current.components
           <<(current.components==1?" piece":" pieces")<<"   /   "<<current.boundary
           <<(current.boundary==1?" open edge":" open edges");
        return msg.str();
    }
    string meshChecks()const{
        ostringstream msg;msg<<(exported?"Saved":"Preview");
        msg<<"   /   ";
        if(current.mainOnly)msg<<"Largest only   /   "<<current.detachedTriangles<<" detached triangles removed   /   ";
        if(!current.evidence.reason.empty())msg<<current.evidence.reason<<". Used all returns   /   ";
        else if(current.evidence.applied)msg<<(current.evidence.mode==MeshEvidence::Blue?"Blue only":"Adaptive")<<"   /   ";
        else msg<<"All returns   /   ";
        if(current.evidence.remoteSamples||current.tagSamples)msg<<"Plate cleanup   /   ";
        if(current.depth.ranges.verifiedVertices)msg<<"Multi-view depth   /   ";
        else if(current.depth.aligned)msg<<"Stereo markers   /   ";
        else if(current.detail.precisionMode)msg<<(current.detail.repeatVertices?
            "Precision   /   "+to_string(current.detail.repeatVertices)+" vertices supported":"Precision   /   Too few repeat views, used Fine detail")<<"   /   ";
        else if(current.detail.enabled)msg<<"Recorded depth   /   ";
        if(current.detail.precisionMode)msg<<(current.detail.repeatVertices?
            "Precision   /   "+to_string(current.detail.repeatVertices)+" vertices supported":"Precision   /   Too few repeat views, used Fine detail")<<"   /   ";
        else if(current.detail.enabled)msg<<(current.detail.adjusted?"Fine detail":"Detail unchanged")<<"   /   ";
        if(builtWith.featureMM>0){
            if(!current.depth.ranges.localVertices)msg<<"Width unavailable   /   ";
            else msg<<plate::fmt(builtWith.featureMM,2)<<" mm target   /   ";
        }
        if(current.frameFit.enabled)msg<<(current.frameFit.method=="joint"?"Markers + surfaces":
            current.frameFit.method=="markers"?"Markers refitted":
            current.frameFit.applied?"Frames aligned":current.depth.aligned?"No extra shifts":"Recorded poses kept")<<"   /   ";
        if(current.autoPlate&&current.removedPlate)msg<<"Plate removed   /   ";
        msg<<(current.surfels?"Support "+plate::fmt(builtWith.support,1):"Raw rays");
        return msg.str();
    }
    cv::Mat scene,stillPixels,movingPixels,stillDepth;
    // Keep the full-window GDI back buffer across paints. At 4K, creating
    // and destroying it on each input report allocates 32 MB per frame.
    ViewPresenter presenter;
    bool testPresent=false;
    struct BackBuffer {
        HDC dc{};
        HBITMAP bitmap{};
        void* pixels=nullptr;
        HGDIOBJ before{};
        int width=0,height=0;
        void clear(){
            if(dc&&before)SelectObject(dc,before);
            if(bitmap)DeleteObject(bitmap);
            if(dc)DeleteDC(dc);
            dc=nullptr;bitmap=nullptr;before=nullptr;pixels=nullptr;width=height=0;
        }
        HDC prepare(HDC out,int w,int h){
            if(dc&&width==w&&height==h)return dc;
            clear();
            dc=CreateCompatibleDC(out);
            BITMAPINFO info{};
            auto& b=info.bmiHeader;b.biSize=sizeof(b);b.biWidth=w;b.biHeight=-h;
            b.biPlanes=1;b.biBitCount=32;b.biCompression=BI_RGB;
            bitmap=CreateDIBSection(out,&info,DIB_RGB_COLORS,&pixels,nullptr,0);
            if(!bitmap)bitmap=CreateCompatibleBitmap(out,w,h);
            if(!dc||!bitmap||!(before=SelectObject(dc,bitmap))){clear();return out;}
            width=w;height=h;return dc;
        }
        ~BackBuffer(){clear();}
    } backBuffer;
    RECT viewport{};
    void present(HDC out,HDC dc){
        bool draw3D=inScan()||(!setupPage&&wizard==Off&&!view.empty());
        bool composite=draw3D&&(!offlineTest||testPresent)&&backBuffer.pixels&&viewport.left>=0&&viewport.top>=0&&
            viewport.right<=w&&viewport.bottom<=h&&viewport.right>viewport.left&&viewport.bottom>viewport.top;
        if(!composite&&presenter.attached)presenter.clear();
        if(dc==out)return;
        if(composite){
            // Finish every queued GDI operation before the GPU reads the DIB.
            GdiFlush();
            auto pixels=static_cast<const BYTE*>(backBuffer.pixels)+4*(size_t(viewport.top)*w+viewport.left);
            if(presenter.show(win,viewport,pixels,w*4)){
                int state=SaveDC(out);
                if(state)ExcludeClipRect(out,viewport.left,viewport.top,viewport.right,viewport.bottom);
                BitBlt(out,0,0,w,h,dc,0,0,SRCCOPY);
                if(state)RestoreDC(out,state);
                return;
            }
        }
        // Remote sessions and older drivers may lack composition support.
        if(draw3D&&!offlineTest)DwmFlush();
        BitBlt(out,0,0,w,h,dc,0,0,SRCCOPY);
        GdiFlush();
    }
    int u(int v)const{return int(round(v*dpi));}
    HWND item(int id){return GetDlgItem(win,id);}
    static void fill(HDC dc,RECT r,COLORREF color){
        SetDCBrushColor(dc,color);FillRect(dc,&r,(HBRUSH)GetStockObject(DC_BRUSH));
    }
    void line(HDC dc,RECT r,string s,HFONT font,COLORREF color,int flags=DT_LEFT){
        SetBkMode(dc,TRANSPARENT);SetTextColor(dc,color);
        auto old=SelectObject(dc,font);
        DrawTextA(dc,s.c_str(),-1,&r,flags|DT_SINGLELINE|DT_VCENTER|DT_END_ELLIPSIS|DT_NOPREFIX);
        SelectObject(dc,old);
    }
    // There are two working pages. Only controls for the current job
    // are visible. A finished or reopened scan goes straight to Review.
    bool setupPage=true,advanced=false,fused=false;
    int arranged=-1;
    bool pointLayout=false;
    SpacedCloud spaced,pendingCloud;
    double spacing=.50;
    bool includePlate=false,focusPart=false;
    bool selectedFocus=false,selectedPlate=false;
    PartFocus focus;
    vector<uchar> inside;
    Cloud uniform;
    PointLight coverageLight,pointLight,pendingLight;
    FrontLayer reviewLayer;
    int page()const{return inScan()?3:wizard!=Off?2:setupPage?0:1;}
    bool pageButton(int id)const{
        if(id==ScanTab||id==ReviewTab||id==Load||id==Folder)return true;
        if(setupPage)return id==Preview||id==Preset||id==Table||id==Calibrate||
                              (id>=Card0&&id<=Last);
        bool cloud=saved.samples>0;
        if(id==Reset)return true;
        if(id==SavePicks)return !heat&&!fused&&!picks.empty();
        if(!cloud)return id==OpenBase&&!baseFile.empty();
        if(id==Lasso)return heat||fused;
        if(id==RemoveSelected)return lasso.active;
        if(id==UndoCut)return (heat||fused)&&!lasso.history.empty();
        if(id==Options)return true;
        if(id==ExportPoints)return fused;
        if(id==Spacing)return advanced&&fused;
        if(id==IncludePlate)return advanced&&(fused||(heat&&!focus.mask.empty()));
        if(id==Evidence)return advanced;
        if(id==SlotA||id==SlotB)return !heat&&!fused&&other.available()&&!changed();
        if(id==Revert)return !fused&&changed();
        if(id==Fusion||id==Crop||id==Pitch||id==Repeat||id==Support||id==FitMethod||id==Weight||
           id==Feature||id==Restore||id==ObjectMenu||id==BlockCheck)return advanced&&!fused;
        return id==Add||id==Build||id==Heat||id==ShowPoints||(id==ShowMesh&&!faces.empty());
    }
    void rounded(HDC dc,RECT r,COLORREF color,COLORREF outline,int radius=9){
        auto pen=CreatePen(PS_SOLID,max(1,u(1)),outline);
        auto brush=CreateSolidBrush(color);
        auto before=SelectObject(dc,pen),old=SelectObject(dc,brush);
        RoundRect(dc,r.left,r.top,r.right,r.bottom,u(radius*2),u(radius*2));
        SelectObject(dc,old);SelectObject(dc,before);DeleteObject(brush);DeleteObject(pen);
    }
    void drawChoice(DRAWITEMSTRUCT *b){
        int card=int(b->CtlID)-Card0,idx=scanChoices[card];
        constexpr const char* examples[]={"Automatic plate detection","Fine details on one part",
            "Keep separate pieces together","Full area, no plate crop"};
        static_assert(size(examples)==size(scanChoices));
        RECT r=b->rcItem;HDC dc=b->hDC;
        bool picked=scanObject==idx;
        auto tone=picked?accent:quiet;
        fill(dc,r,bg);
        rounded(dc,r,picked?RGB(24,31,42):RGB(23,23,26),picked?accent:RGB(48,48,53),14);
        int cy=r.bottom/2,cx=u(33);
        auto pen=CreatePen(PS_SOLID,max(1,u(2)),tone);
        auto oldPen=SelectObject(dc,pen);auto brush=SelectObject(dc,GetStockObject(NULL_BRUSH));
        auto circle=[&](int x,int y,int rad){Ellipse(dc,cx+u(x-rad),cy+u(y-rad),cx+u(x+rad),cy+u(y+rad));};
        auto path=[&](initializer_list<pair<int,int>> vertices){
            bool start=true;for(auto [i,j]:vertices){
                if(start)MoveToEx(dc,cx+u(i),cy+u(j),nullptr);else LineTo(dc,cx+u(i),cy+u(j));start=false;
            }
        };
        if(idx==0){
            path({{-14,-8},{0,-15},{14,-8},{14,8},{0,15},{-14,8},{-14,-8},{0,0},{14,-8}});
            path({{0,0},{0,15}});
        }else if(idx==1){
            circle(0,0,6);
            for(int a:{-1,1})for(int b:{-1,1})path({{a*14,b*7},{a*14,b*14},{a*7,b*14}});
        }else if(idx==4){circle(-9,6,6);circle(8,6,6);circle(0,-9,6);}
        else{
            path({{-13,13},{13,-13},{2,-13}});path({{13,-13},{13,-2}});
            path({{-13,2},{-13,13},{-2,13}});
        }
        SelectObject(dc,brush);SelectObject(dc,oldPen);DeleteObject(pen);
        line(dc,{u(60),cy-u(26),r.right-u(8),cy+u(1)},objects[idx].title,body,picked?accent:fg);
        line(dc,{u(60),cy+u(1),r.right-u(8),cy+u(26)},examples[card],small,quiet);
        if(b->itemState&ODS_FOCUS)DrawFocusRect(dc,&r);
    }
    // Child windows stay outside the rendered area. The rail at the
    // bottom owns edits on the left and output on the right.
    int divider=0;
    int cardWidth()const{return min(u(342),(w-u(80))/2);}
    int cardLeft()const{return w/2-cardWidth()-u(7);}
    int cardTop()const{return (viewport.top+viewport.bottom)/2-u(93);}
    void arrangePage(){
        auto place=[&](int id,int x,int y,int width,int height=36){
            if(pageButton(id))MoveWindow(item(id),x,y,u(width),u(height),TRUE);
        };
        place(ScanTab,u(111),u(10),86,34);
        place(ReviewTab,u(201),u(10),78,34);
        place(Load,w-u(182),u(10),78,34);
        place(Folder,w-u(98),u(10),84,34);
        int y=viewport.bottom+u(10);
        divider=0;
        if(setupPage){
            place(Preset,u(14),y,140);place(Table,u(162),y,191);
            place(Calibrate,w-u(336),y,125);place(Preview,w-u(203),y,189);
            for(int i=0;i<int(size(scanChoices));i++)
                MoveWindow(item(Card0+i),cardLeft()+(i%2)*(cardWidth()+u(14)),cardTop()+(i/2)*u(120),
                    cardWidth(),u(106),TRUE);
            return;
        }
        int mid=w/2-u(faces.empty()?94:132);
        place(Heat,mid,u(10),102,34);
        place(ShowPoints,mid+u(106),u(10),80,34);
        place(ShowMesh,mid+u(190),u(10),74,34);
        place(Reset,w-u(284),u(10),92,34);
        int x=u(14);
        auto next=[&](int id,int width){
            if(!pageButton(id))return;
            place(id,x,y,width);x+=u(width+6);
        };
        next(Lasso,92);next(RemoveSelected,74);next(UndoCut,78);
        next(SlotA,120);next(SlotB,120);next(SavePicks,100);
        if(x>u(14)&&saved.samples){divider=x+u(6);x+=u(19);}
        next(Add,142);next(Revert,120);
        place(OpenBase,w-u(182),y,168);
        place(ExportPoints,w-u(435),y,136);
        place(Options,w-u(291),y,108);
        place(Build,w-u(175),y,161);
        if(!advanced)return;
        int left=side+u(14);
        auto row=[&](int id,int top,int offset=0,int width=248){
            place(id,left+u(offset),viewport.top+u(top),width,32);
        };
        if(fused){
            row(Spacing,79);row(IncludePlate,151);row(Evidence,189);
        }else{
            row(Restore,10,172,76);row(ObjectMenu,54);row(Fusion,92);
            row(Pitch,163,0,121);row(Support,163,127,121);
            row(Feature,201);row(FitMethod,239,0,121);row(Weight,239,127,121);
            row(Crop,310);row(Evidence,348);row(Repeat,386);
            row(IncludePlate,424);row(BlockCheck,470);
        }
    }
    void glyph(HDC dc,int id,int x,int y,COLORREF ink){
        auto pen=CreatePen(PS_SOLID,max(1,int(round(dpi*1.35f))),ink);
        auto old=SelectObject(dc,pen),brush=SelectObject(dc,GetStockObject(NULL_BRUSH));
        auto path=[&](initializer_list<pair<int,int>> points){
            bool first=true;
            for(auto [i,j]:points){
                if(first)MoveToEx(dc,x+u(i),y+u(j),nullptr);
                else LineTo(dc,x+u(i),y+u(j));
                first=false;
            }
        };
        auto ring=[&](int a,int b,int c,int d){Ellipse(dc,x+u(a),y+u(b),x+u(c),y+u(d));};
        switch(id){
        case 0:
            path({{-9,-5},{0,-10},{9,-5},{9,5},{0,10},{-9,5},{-9,-5},{0,0},{9,-5}});
            path({{0,0},{0,10}});break;
        case Reset:
            for(int a:{-1,1})for(int b:{-1,1})path({{a*3,b*7},{a*7,b*7},{a*7,b*3}});
            break;
        case Lasso:
            ring(-8,-7,9,5);ring(-6,0,-1,6);path({{-3,5},{-1,8},{3,8}});break;
        case Options:
            for(int a:{-1,1}){
                path({{-8,a*4},{a*3-2,a*4}});path({{a*3+2,a*4},{8,a*4}});
                ring(a*3-2,a*4-2,a*3+3,a*4+3);
            }break;
        case Add:
            path({{-3,0},{7,0}});path({{2,-5},{2,5}});break;
        case UndoCut:
            path({{-2,-6},{-7,-1},{-2,4}});path({{-7,-1},{3,-1},{6,1},{6,6}});break;
        case Load:
            path({{-8,4},{-8,-6},{-2,-6},{0,-4},{6,-4},{6,-1}});
            path({{-8,6},{-5,-1},{9,-1},{6,6},{-8,6}});break;
        }
        SelectObject(dc,brush);SelectObject(dc,old);DeleteObject(pen);
    }
    void paintPage(HDC dc){
        const auto border=RGB(50,50,55);
        int bottom=viewport.bottom;
        fill(dc,{0,0,w,viewport.top},panel);
        fill(dc,{0,viewport.top-u(1),w,viewport.top},border);
        fill(dc,{0,bottom,w,h},panel);
        fill(dc,{0,bottom,w,bottom+u(1)},border);
        if(divider)fill(dc,{divider,bottom+u(16),divider+u(1),bottom+u(40)},border);
        glyph(dc,0,u(25),u(27),fg);
        line(dc,{u(44),0,u(97),viewport.top},SF_NAME,body,fg);
        fill(dc,{u(96),u(16),u(97),u(38)},border);
        if(setupPage){
            int x=cardLeft(),y=cardTop();
            line(dc,{x,y-u(59),w,y-u(19)},"What are you scanning?",title,fg);
            line(dc,{u(14),bottom+u(46),u(154),h},"Laser mode",small,quiet,DT_CENTER);
            line(dc,{u(162),bottom+u(46),u(353),h},"Tracking",small,quiet,DT_CENTER);
            line(dc,{u(340),0,w-u(200),viewport.top},"INSPIRE 2",small,quiet,DT_CENTER);
        }else if(advanced){
            fill(dc,{side,viewport.top,w,bottom},panel);
            fill(dc,{side,viewport.top,side+u(1),bottom},border);
            auto hint=[&](int y,string name){
                line(dc,{side+u(16),viewport.top+u(y),w-u(12),viewport.top+u(y+26)},name,small,quiet);
            };
            line(dc,{side+u(16),viewport.top,side+u(180),viewport.top+u(52)},fused?"Point settings":"Mesh settings",body,fg);
            if(fused){hint(51,"Point spacing");hint(123,"Measurements");}
            else{hint(135,"Resolution and fitting");hint(282,"Measurements");}
        }
    }
    int selectItem(int id,const vector<string>& labels,int selected){
        HMENU menu=CreatePopupMenu();
        for(int i=0;i<int(labels.size());i++)AppendMenuA(menu,MF_STRING|(i==selected?MF_CHECKED:0),i+1,labels[i].c_str());
        RECT pos;GetWindowRect(item(id),&pos);
        if(id==Fusion){
            AppendMenuA(menu,MF_SEPARATOR,0,nullptr);
            AppendMenuA(menu,MF_STRING|(draft.onePiece?MF_CHECKED:0),labels.size()+1,
                "Largest surface only    -    remove every detached piece");
        }
        int n=TrackPopupMenu(menu,TPM_RETURNCMD|TPM_NONOTIFY,pos.left,pos.bottom,0,win,nullptr);
        DestroyMenu(menu);return n-1;
    }
    void button(DRAWITEMSTRUCT *b){
        if(b->CtlID>=Card0&&b->CtlID<=Last){drawChoice(b);return;}
        char text[128]{};GetWindowTextA(b->hwndItem,text,128);
        bool off=b->itemState&ODS_DISABLED;
        bool main=!off&&(b->CtlID==Preview||b->CtlID==Record||(b->CtlID==Build)||
                        b->CtlID==ExportPoints||b->CtlID==OpenBase);
        bool on=(b->CtlID==Lasso&&lasso.active)||(b->CtlID==ScanTab&&setupPage)||(b->CtlID==ReviewTab&&!setupPage)||
                (b->CtlID==Heat&&heat)||(b->CtlID==ShowPoints&&fused)||
                (b->CtlID==ShowMesh&&!heat&&!fused&&!faces.empty())||(b->CtlID==Options&&advanced)||
                (b->CtlID==SlotA&&!showingB)||(b->CtlID==SlotB&&showingB);
        auto color=off?RGB(30,30,33):main?RGB(237,237,240):on?RGB(58,59,64):RGB(39,39,43);
        if(b->itemState&ODS_SELECTED)color=main?RGB(205,208,215):RGB(70,70,75);
        fill(b->hDC,b->rcItem,inScan()?bg:panel);
        rounded(b->hDC,b->rcItem,color,on?RGB(105,106,112):color);
        auto ink=off?RGB(114,114,123):main?bg:fg;
        RECT label=b->rcItem;
        int id=b->CtlID;
        if(!inScan()&&wizard==Off&&(id==Reset||id==Lasso||id==UndoCut||id==Load||id==Options||(id==Add&&!unsaved))){
            glyph(b->hDC,id,u(17),label.bottom/2,ink);
            label.left+=u(21);
        }
        line(b->hDC,label,text,body,ink,DT_CENTER);
        if(b->itemState&ODS_FOCUS)DrawFocusRect(b->hDC,&b->rcItem);
    }
    void caption(int id,string name,bool active){
        char old[128]{};GetWindowTextA(item(id),old,128);
        if(name!=old)SetWindowTextA(item(id),name.c_str());
        if(bool(IsWindowEnabled(item(id)))!=active)EnableWindow(item(id),active);
    }
    void buttons(){
        bool idle=job==Idle,cam=(job==Camera||job==Watching)&&!live->stop;
        bool setup=wizard!=Off;
        bool scanning=inScan();
        if(!scanning&&(arranged!=page()||pointLayout!=fused||arrangedTools!=toolsMask()))layout();
        if(scanning!=scanLayout){
            cancelMouse();
            stopMotion();
            if(scanning)dashboard.reset();
            else{dashboard.scene.release();dashboard.front=FrontLayer{};}
            layout();
        }
        for(int id=Preset;id<=Last;id++){
            bool visible=!setup||id==Stop||(id==Preview&&(wizard==Prepare||(wizard==Review&&live->routine.offer)))||
                (wizard==BlockReview&&id==Preview&&!faces.empty())||
                (id==Table&&wizard==Prepare&&activeId!="factory")||(id==Folder&&wizard==Review);
            if(scanning)visible=id==Reset||id==Record||id==Stop;
            else if(!setup)visible=pageButton(id);
            if(bool(GetWindowLongPtr(item(id),GWL_STYLE)&WS_VISIBLE)!=visible)ShowWindow(item(id),visible?SW_SHOWNA:SW_HIDE);
        }
        if(scanning){
            bool paused=false;
            {lock_guard<mutex> lk(live->imageLock);paused=live->monitor&&live->monitor->stats.frames>0;}
            caption(Reset,dashboard.manual?"Follow scanner":"Reset view",true);
            caption(Record,live->record?"Pause":paused?"Resume":live->temporary?"Scan in RAM":"Scan",cam);
            caption(Stop,paused||live->record?(live->temporary?"Stop and review":"Stop and save"):"Stop preview",cam);
            return;
        }
        if(wizard==BlockReview){
            caption(Preview,measureMesh?"Check raw points":"Check mesh",idle);
            caption(Stop,"Back to view",idle);
            return;
        }else if(setup){
            caption(Preview,wizard==Review?"Apply local profile":resumePlate.views.empty()?"Begin plate check":"Continue plate check",idle&&activeId!="invalid");
            caption(Stop,wizard==Guiding?"Cancel":"Done",idle||cam);
            caption(Table,"Restore factory geometry",idle);
            caption(Folder,"Open reports",idle);
            return;
        }
        caption(ScanTab,"Capture",idle);caption(ReviewTab,"Review",idle&&!view.empty());
        caption(Options,"Settings",idle);
        caption(Lasso,lasso.active?"Cancel":"Lasso",idle);
        caption(RemoveSelected,"Delete",idle&&lasso.selected());
        caption(UndoCut,"Undo",idle);
        caption(ShowPoints,"Points",idle&&saved.samples>0);
        caption(ShowMesh,"Mesh",idle&&saved.samples>0);
        caption(Spacing,plate::fmt(spacing,2)+" mm     /     Change...",idle);
        caption(IncludePlate,focusPart?"Area   /   Main part ...":fused&&includePlate?"Area   /   Full scene ...":"Area   /   Above plate ...",idle);
        caption(ExportPoints,unsaved?"Save scan first":"Export points",idle&&!unsaved&&!uniform.empty());
        for(int i=0;i<int(size(scanChoices));i++)caption(Card0+i,objects[scanChoices[i]].title,idle);
        caption(Calibrate,activeId=="invalid"?"Check profile":"Calibrate",idle);
        caption(BlockCheck,"Check block",idle&&saved.samples>0);
        caption(ObjectMenu,draft.title()+" ...",idle);
        caption(Restore,"Reset",idle&&!(draft==captureDefaults));
        caption(Revert,"Undo changes",idle&&changed());
        if(other.available()){
            caption(SlotA,"A   "+compareLabel(showingB?other.recipe:builtWith,showingB?builtWith:other.recipe),idle);
            caption(SlotB,"B   "+compareLabel(showingB?builtWith:other.recipe,showingB?other.recipe:builtWith),idle);
        }
        caption(Heat,"Coverage",idle&&!coverageNote.empty());
        caption(Preset,alt?"Alternate":"Parallel",idle);
        caption(Table,table?"Fixed + turntable":"Free movement",idle);
        caption(Preview,storageGap?"Preview   /   RAM only":"Start preview",idle);
        bool plateWatcher=job==Watching&&live->calibrate;
        caption(Record,live->record&&cam?"Pause":"Scan",cam&&!plateWatcher);
        caption(Stop,plateWatcher?"Cancel":"Stop and save",cam);
        caption(Load,"Open",idle);
        caption(OpenBase,"Open base scan",idle);
        const auto& r=draft;
        caption(Crop,r.crop==4?"Plate   /   Automatic ...":r.crop==3?"Crop   /   Main footprint ...":
                r.crop==2?"Crop   R45 x 54 mm ...":r.crop?"Crop   R64 x 96 mm ...":"Plate crop    OFF ...",idle);
        caption(Evidence,"Evidence   /   "+r.evidenceName()+" ...",idle);
        caption(Pitch,"Grid  "+plate::fmt(gridSpacing[r.pitch],2)+" mm",idle);
        caption(Support,"Support  "+plate::fmt(r.support,1),idle);
        caption(FitMethod,fitNames[r.estimator],idle&&r.blend);
        caption(Weight,"Weight "+to_string(int(r.confidence*100))+"%",idle&&r.blend);
        bool inspecting=currentMesh()&&!fused&&!heat;
        caption(Build,job==Meshing?"Building preview...":job==WritingMesh?"Saving mesh...":
                inspecting?(unsaved?"Save scan first":previewOnly?"Preview in RAM":
                            exported?"Save mesh copy":"Save mesh (.ply)"):
                currentMesh()||cached()?"View mesh":changed()?"Update preview":"Preview mesh",
                idle&&saved.samples>0&&(!inspecting||(!previewOnly&&!unsaved)));
        caption(Folder,"Exports",true);
        caption(Reset,"Fit view",idle&&!view.empty());
        caption(SavePicks,"Save picks",idle&&picks.size()>=4);
        caption(Add,unsaved?"Save scan":"Combine scans",idle&&saved.samples>0);
        caption(Fusion,r.onePiece?r.surface()+"   /   Largest only":"Surface   /   "+r.surface()+" ...",idle);
        caption(Repeat,r.repeat=="off"?"Repeats   /   Optional ...":r.repeat=="views"?"Require two angles ...":"Require two passes ...",idle);
        caption(Feature,!r.canFitWidth()?"Smallest detail   /   Off":r.featureMM==0?"Smallest detail   /   Auto ...":
                "Smallest detail   /   "+plate::fmt(r.featureMM,2)+" mm ...",idle&&r.canFitWidth());
    }
    // The set of contextual controls also changes on undo, comparison,
    // first landmark and file loads, even if the active layer stays put.
    uint64_t arrangedTools=0;
    uint64_t toolsMask()const{
        static_assert(Last-Preset<64);
        uint64_t mask=0;
        for(int id=Preset;id<=Last;id++)if(pageButton(id))mask|=uint64_t(1)<<(id-Preset);
        return mask;
    }
    void layout(){
        arrangedTools=toolsMask();
        RECT r;GetClientRect(win,&r);w=r.right;h=r.bottom;
        // Keep normal windows at Windows scaling. Grow the controls on
        // large canvases, keeping enough room for the live 3D view.
        float scale=max(baseDpi,floorf(min(w/1440.f,h/810.f)*8.f)/8.f);
        if(scale!=dpi){dpi=scale;makeFonts();}
        side=w-u(270);
        scanLayout=inScan();arranged=page();pointLayout=fused;
        if(scanLayout){
            dashboard.layout(w,h,dpi,body,title,small);
            auto place=[&](int id,RECT p){
                MoveWindow(item(id),p.left,p.top,p.right-p.left,p.bottom-p.top,TRUE);
            };
            place(Reset,dashboard.fit);place(Record,dashboard.record);place(Stop,dashboard.stop);
            viewport=dashboard.cloud;
            InvalidateRect(win,nullptr,FALSE);
            return;
        }
        if(wizard==Off){
            side=advanced&&!setupPage?w-u(276):w;
            viewport={0,u(54),side,h-u(76)};
            arrangePage();scene.release();InvalidateRect(win,nullptr,FALSE);return;
        }
        int rows[]={105,147,195,237,237,323,365,407,533,575,575,323,449,491,61,407,617,617};
        for(int i=Preset;i<=BlockCheck;i++){
            int x=side+u(20),width=u(230);
            if(i==Record)width=u(84);
            if(i==Stop){x+=u(92);width-=u(92);}
            if(i==Load||i==Folder||i==Calibrate)width=u(121);
            if(i==Pitch)width=u(104);
            if(i==Heat){x+=u(110);width=u(120);}
            if(i==Add||i==Reset||i==BlockCheck){x+=u(127);width=u(103);}
            MoveWindow(item(i),x,u(rows[i-Preset]),width,u(36),TRUE);
        }
        viewport={u(22),u(88),side-u(22),h-u(94)};
        scene.release();
        InvalidateRect(win,nullptr,FALSE);
    }
    void makeFonts(){
        DeleteObject(body);DeleteObject(title);DeleteObject(small);
        auto font=[&](int n,int weight){return CreateFontW(-u(n),0,0,0,weight,0,0,0,DEFAULT_CHARSET,
            OUT_DEFAULT_PRECIS,CLIP_DEFAULT_PRECIS,CLEARTYPE_QUALITY,DEFAULT_PITCH,L"Segoe UI");};
        body=font(15,FW_SEMIBOLD);title=font(24,FW_SEMIBOLD);small=font(13,FW_NORMAL);
    }
    void init(){
        makeFonts();
        for(int i=Preset;i<=Last;i++)
            CreateWindowExA(0,"BUTTON","",WS_VISIBLE|WS_CHILD|WS_TABSTOP|BS_OWNERDRAW,
                0,0,0,0,win,(HMENU)(INT_PTR)i,GetModuleHandle(nullptr),nullptr);
        BOOL dark=TRUE;DwmSetWindowAttribute(win,20,&dark,4);
        puck.init(win);refreshProfile();checkSpace();buttons();layout();SetTimer(win,2,350,nullptr);
    }
    ~Studio(){DeleteObject(body);DeleteObject(title);DeleteObject(small);}
    void stopMotion(){
        puck.stop();KillTimer(win,3);lastPuckMotion=0;
        if(navigating){navigating=false;scene.release();InvalidateRect(win,nullptr,FALSE);}
    }
    void reset(){stopMotion();camera=View3D{};lastVisible.reset();scene.release();}
    void fitView(){
        cancelMouse();
        if(inScan()){stopMotion();dashboard.reset();InvalidateRect(win,nullptr,FALSE);return;}
        fitSaved();
    }
    void fitSaved(bool keepRotation=false){
        auto old=camera;
        reset();
        camera.R=keepRotation?old.R:homeRotation;
        bool map=heat&&!colored.empty();
        const auto& selected=fused?uniform:map?colored:view;
        camera.frame(selected,map&&focusPart?(anchors.empty()?&inside:&anchors):nullptr);
        InvalidateRect(win,nullptr,FALSE);
    }
    // Orient inspection views to the plate when its plane is known.
    // Without a marker map, use the file's own X and upward -Y axes.
    V axisX{1,0,0},axisY{0,-1,0},axisZ{0,0,-1};
    bool plateAxes=false;
    void updateAxes(){
        Coverage ref;
        if(saved.samples)ref.detectPlate(saved.world);
        plateAxes=ref.plate;
        axisZ=ref.plate?ref.normal:V(0,0,-1);
        axisX=cv::normalize(axisZ.cross(V(0,1,0)));
        if(length(axisX)<.99)axisX=cv::normalize(axisZ.cross(V(0,0,1)));
        axisY=axisZ.cross(axisX);
    }
    void presetView(int id){
        if(!hasView()||inScan()||dragButton)return;
        fitSaved();
        if(!id){camera.R=M::eye();return;}
        V eye,up=axisZ;
        switch(id){
        case 1:eye=cv::normalize(axisX-axisY+axisZ);break;
        case 2:eye=axisZ;up=axisY;break;
        case 3:eye=-axisY;break;
        case 4:eye=axisX;break;
        case 5:eye=-axisX;break;
        case 6:eye=axisY;break;
        case 7:eye=-axisZ;up=axisY;break;
        default:return;
        }
        V right=cv::normalize(up.cross(eye)),down=right.cross(eye);
        camera.R=M(right[0],right[1],right[2],down[0],down[1],down[2],-eye[0],-eye[1],-eye[2]);
    }
    RECT viewControl()const{
        return {viewport.left+u(8),viewport.bottom-u(106),viewport.left+u(99),viewport.bottom-u(6)};
    }
    bool meshVisible()const{return hasView()&&!inScan()&&!heat&&!fused&&!faces.empty();}
    RECT lightControl()const{
        auto box=viewControl();
        return {box.right,box.bottom-u(23),box.right+u(126),box.bottom};
    }
    void toggleLight(){
        if(!meshVisible()||drag)return;
        reliefOn=!reliefOn;
        scene.release();InvalidateRect(win,nullptr,FALSE);
    }
    void viewMenu(){
        if(!hasView()||inScan()||drag)return;
        stopMotion();
        HMENU menu=CreatePopupMenu();
        const char* items[]={"Scan view\t1","Isometric\t2","Top\t3","Front\t4","Right\t5","Left\t6","Back\t7","Bottom\t8"};
        AppendMenuA(menu,MF_STRING|MF_GRAYED,0,plateAxes?"Plate axes":"File axes");
        for(int i=0;i<8;i++)AppendMenuA(menu,MF_STRING,i+1,items[i]);
        auto box=viewControl();POINT p{box.right,box.bottom};ClientToScreen(win,&p);
        int selected=TrackPopupMenu(menu,TPM_RETURNCMD|TPM_NONOTIFY|TPM_BOTTOMALIGN,p.x,p.y,0,win,nullptr);
        DestroyMenu(menu);
        if(selected)presetView(selected-1);
    }
    void paintViewTools(HDC dc){
        auto box=viewControl();
        int x=(box.left+box.right)/2,y=box.top+u(39);
        const COLORREF ink[]={RGB(253,143,131),RGB(108,223,172),RGB(105,180,253)};
        const V dirs[]={camera.R*axisX,camera.R*axisY,camera.R*axisZ};
        // The furthest axis is drawn first. Axes nearly parallel to the
        // view direction collapse to the origin rather than piling up text.
        array<int,3> order={0,1,2};
        sort(order.begin(),order.end(),[&](int a,int b){return dirs[a][2]>dirs[b][2];});
        POINT labels[3]{};int placed=0;
        for(int i:order){
            auto d=dirs[i];
            double l=hypot(d[0],d[1]);if(l<.25)continue;
            auto pen=CreatePen(PS_SOLID,max(1,u(2)),ink[i]);
            auto old=SelectObject(dc,pen);MoveToEx(dc,x,y,nullptr);
            LineTo(dc,x+cvRound(d[0]*u(24)),y+cvRound(d[1]*u(24)));
            SelectObject(dc,old);DeleteObject(pen);
            int a=x+cvRound(d[0]*(u(24)+u(9)/l)),b=y+cvRound(d[1]*(u(24)+u(9)/l));
            for(int j=0;j<placed;j++)if(abs(labels[j].x-a)<u(14)&&abs(labels[j].y-b)<u(15)){
                if(abs(d[1])>abs(d[0]))a=labels[j].x+(a>=labels[j].x?u(15):-u(15));
                else b=labels[j].y+(b>=labels[j].y?u(16):-u(16));
            }
            labels[placed++]={a,b};
            line(dc,{a-u(8),b-u(10),a+u(8),b+u(10)},string(1,"XYZ"[i]),small,ink[i],DT_CENTER);
        }
        fill(dc,{x-u(2),y-u(2),x+u(2),y+u(2)},fg);
        RECT menu{box.left+u(9),box.bottom-u(23),box.right-u(9),box.bottom};
        fill(dc,menu,RGB(37,48,61));line(dc,menu,"Views...",small,fg,DT_CENTER);
        if(meshVisible()){
            auto r=lightControl();
            fill(dc,r,reliefOn?RGB(31,83,81):RGB(37,48,61));
            line(dc,r,"Relief light   L",small,reliefOn?accent:fg,DT_CENTER);
        }
        int w=viewport.right-viewport.left,h=viewport.bottom-viewport.top;
        if(w<1||h<1)return;
        double unit=camera.scale(w,h),target=u(114)/unit;
        double base=pow(10.,floor(log10(target))),ratio=target/base;
        double mm=base*(ratio>=5?5:ratio>=2?2:1);
        int n=cvRound(unit*mm),r=viewport.right-u(19),b=viewport.bottom-u(18);
        int t=max(1,u(1));
        fill(dc,{r-n,b,r,b+t},quiet);
        for(int a:{r-n,r-t})fill(dc,{a,b-u(5),a+t,b+t},quiet);
        ostringstream scale;scale<<setprecision(3)<<mm<<" mm";
        line(dc,{r-n-u(18),b-u(31),r+u(18),b-u(6)},scale.str(),small,fg,DT_CENTER);
    }
    bool canNavigate()const{
        return hasView()&&GetForegroundWindow()==win&&!IsIconic(win);
    }
    void beginOrbit(){
        if(inScan()||scene.empty()||hypot(camera.panX,camera.panY)<.22)return;
        if(!triangleFrame&&!reviewLayer.drawn)return;
        // When zoomed in on a detail, use the visible surface nearest the
        // middle of the view as the orbit center. A distant center would
        // sweep the whole detail out of the window on the first drag.
        int w=scene.cols,h=scene.rows;
        if(!triangleFrame){
            if(reviewLayer.orbitTarget){
                V p(*reviewLayer.orbitTarget);p[2]*=camera.scale(w,h);
                camera.orbitAbout(camera.unproject(p,w,h));
            }
            return;
        }
        const auto& depth=zbuffer;
        if(depth.empty()||depth.size()!=scene.size())return;
        int step=max(1,min(w,h)/220);
        double best=1e18;
        V pixel;
        for(int y=0;y<h;y+=step){
            const float* z=depth.ptr<float>(y);
            for(int x=0;x<w;x+=step){
                if(!(z[x]<1.e6f))continue;
                double dx=x+.5-w*.5,dy=y+.5-h*.5,d=dx*dx+dy*dy;
                if(d>=best)continue;
                best=d;
                pixel=V(x+.5,y+.5,z[x]);
            }
        }
        if(best<1e18)camera.orbitAbout(camera.unproject(pixel,w,h));
    }
    void cancelMouse(){
        if(!dragButton)return;
        if(lasso.drawing)lasso.clear();
        dragButton=0;pickOnRelease=false;
        if(drag){drag=false;scene.release();InvalidateRect(win,nullptr,FALSE);}
        if(GetCapture()==win)ReleaseCapture();
    }
    void mouseDown(UINT button,int x,int y){
        if(dragButton){pickOnRelease=false;return;}
        if(!hasView()||!PtInRect(&viewport,{x,y}))return;
        if(lasso.active&&canCut()&&button==WM_LBUTTONDOWN){
            stopMotion();lasso.clear();lasso.drawing=true;dragButton=button;
            lasso.extend(x-viewport.left,y-viewport.top,viewport.right-viewport.left,viewport.bottom-viewport.top);
            if(!offlineTest)SetCapture(win);
            InvalidateRect(win,nullptr,FALSE);return;
        }
        if(lasso.selected()){lasso.clear();buttons();InvalidateRect(win,nullptr,FALSE);}
        if(button==WM_LBUTTONDOWN){
            auto control=viewControl(),light=lightControl();
            if(!inScan()&&PtInRect(&control,{x,y})){viewMenu();return;}
            if(meshVisible()&&PtInRect(&light,{x,y})){toggleLight();return;}
        }
        pickOnRelease=button==WM_LBUTTONDOWN&&meshVisible()&&!navigating;
        stopMotion();
        dragButton=button;px=x;py=y;
        if(!offlineTest)SetCapture(win);
    }
    void mouseMove(int x,int y){
        if(lasso.drawing){
            lasso.extend(x-viewport.left,y-viewport.top,viewport.right-viewport.left,viewport.bottom-viewport.top);
            InvalidateRect(win,nullptr,FALSE);return;
        }
        if(!dragButton||!hasView()||(x==px&&y==py))return;
        if(!drag){
            // Only left clicks compete with rotation. Apply the full motion
            // once it clears the click tolerance, even on a quick flick.
            if(dragButton==WM_LBUTTONDOWN&&max(abs(x-px),abs(y-py))<max(3,u(3)))return;
            if(dragButton==WM_LBUTTONDOWN)beginOrbit();
            drag=true;pickOnRelease=false;
        }
        if(dragButton==WM_LBUTTONDOWN)navigation().mouseOrbit(x-px,y-py);
        else{
            double unit=max(1L,min(viewport.right-viewport.left,viewport.bottom-viewport.top));
            navigation().pan((x-px)/unit,(y-py)/unit);
        }
        px=x;py=y;
        scene.release();InvalidateRect(win,nullptr,FALSE);
    }
    void mouseUp(UINT button,int x,int y,bool undo){
        if(dragButton!=button)return;
        mouseMove(x,y);
        if(lasso.drawing){
            lasso.finish(viewport.right-viewport.left,viewport.bottom-viewport.top);
            cancelMouse();buttons();InvalidateRect(win,nullptr,FALSE);return;
        }
        bool pick=pickOnRelease&&meshVisible()&&PtInRect(&viewport,{x,y});
        cancelMouse();
        if(!pick||navigating)return;
        if(scene.empty())project();
        if(edgeProfile||scene.empty()||zbuffer.empty())return;
        int i=x-viewport.left,j=y-viewport.top;
        int w=zbuffer.cols,h=zbuffer.rows;
        if(i<0||i>=w||j<0||j>=h)return;
        if(undo){if(!picks.empty())picks.pop_back();}
        else if(picks.size()<64){
            float z=zbuffer.at<float>(j,i);if(z>=1e6)return;
            picks.push_back(meshCenter+camera.unproject(V(i+.5,j+.5,z),w,h));
        }
        note=to_string(picks.size())+" points selected. Use the same order on both meshes.";
        scene.release();buttons();InvalidateRect(win,nullptr,FALSE);
    }
    void wheelZoom(int delta,POINT screen){
        if(!delta||!hasView())return;
        ScreenToClient(win,&screen);
        if(!PtInRect(&viewport,screen))return;
        // Zoom keeps the current follow mode, unlike a manual orbit.
        pickOnRelease=false;
        (inScan()?dashboard.camera:camera).mouseZoom(double(delta)/WHEEL_DELTA);
        scene.release();InvalidateRect(win,nullptr,FALSE);
    }
    void movePuck(){
        double now=nowSec();
        if(!canNavigate()){stopMotion();return;}
        auto& activeCamera=inScan()?dashboard.camera:camera;
        if(!puck.advance(activeCamera,now)){
            // Restore full resolution when the gesture settles.
            if(faces.empty()||now-lastPuckMotion>=.12)stopMotion();
            return;
        }
        if(inScan()&&(puck.angular.dot(puck.angular)>.0001||
           abs(puck.velocity[0])+abs(puck.velocity[2])>.012))dashboard.manual=true;
        lastPuckMotion=now;
        scene.release();InvalidateRect(win,nullptr,FALSE);
    }
    void projectContent(){
        int width=viewport.right-viewport.left,height=viewport.bottom-viewport.top;
        if(width<1||height<1)return;
        const bool moving=drag||navigating;
        // Keep the same geometry in motion. Only the display resolution may
        // change. The full-resolution depth buffer is rebuilt before picking.
        // Keep the dot grid in physical pixels while navigating. A scaled
        // bitmap would double the minimum mark size in the middle of a pan.
        if(moving&&!faces.empty()&&!heat&&!fused&&int64_t(width)*height>1850000){
            width=(width+1)/2;height=(height+1)/2;
        }
        zbuffer.release();
        auto& pixels=moving?movingPixels:stillPixels;
        pixels.create(height,width,CV_8UC4);scene=pixels;
        edgeProfile=hardwareFrame=false;
        cv::Mat depth=moving?cv::Mat{}:stillDepth;
        double scale=camera.scale(width,height);
        M R=camera.R;V offset=camera.offset(width,height);
        bool map=heat&&!coverageNote.empty();
        triangleFrame=!faces.empty()&&!map&&!fused;
        if(triangleFrame){
            if(reliefOn)relief.build(solid,faces);
            auto light=reliefOn?&relief:nullptr;
            hardwareFrame=renderer.draw(scene,depth,solid,faces,R,scale,offset,moving,light);
            if(!hardwareFrame){
                scene.setTo(cv::Scalar(15,14,14,255));
                depth.create(height,width,CV_32F);depth.setTo(1e6);
                drawMesh(scene,depth,solid,faces,R,scale,offset,light);
            }
            if(!moving)zbuffer=stillDepth=depth;
            return;
        }
        const Cloud& shown=map?colored:fused?uniform:view;
        scene.setTo(cv::Scalar(15,14,14,255));
        auto& layer=reviewLayer;
        double pitchMM=map?Coverage::spacing:fused?spacing:.45;
        layer.begin(width,height,scale,pitchMM);
        size_t stride=fused?(1+shown.size()/500000):1;
        const auto& lighting=map?coverageLight:pointLight;
        for(size_t i=0;i<shown.size();i+=stride){
            V a=R*V(shown[i]);
            // A scanner ray is not a surface normal. A point remains
            // inspectable from either side unless nearer geometry hides it.
            if(map&&focusPart&&!inside[i])continue;
            float x=float(a[0]*scale+offset[0]),y=float(a[1]*scale+offset[1]);
            if(x<0||y<0||x>=width||y>=height)continue;
            float z=float(a[2]+offset[2]/scale);
            auto c=lighting.shade(i,R,z,map?&colors[i]:nullptr);
            auto ink=!map?FrontLayer::CloudPoint:colors[i][0]>=193?FrontLayer::Blue:FrontLayer::Gold;
            layer.add(x,y,z,c,float(pitchMM*scale),ink);
        }
        layer.paint(scene);
    }
    int visibleSamples()const{
        if(edgeProfile)return 1;
        // Check the model before adding landmarks. A handful of stray
        // points, a number or the background must not count as the part.
        int count=0;
        int dx=max(1,scene.cols/240),dy=max(1,scene.rows/180);
        for(int y=dy/2;y<scene.rows;y+=dy){
            auto row=scene.ptr<cv::Vec4b>(y);
            for(int x=dx/2;x<scene.cols;x+=dx){
                if(row[x]!=cv::Vec4b(15,14,14,255)&&++count>=72)return count;
            }
        }
        // Coarse sampling can miss isolated points or a narrow silhouette.
        if(!triangleFrame&&reviewLayer.drawn)return max(count,int(min<size_t>(reviewLayer.drawn,72)));
        if(!count&&triangleFrame&&!zbuffer.empty()){
            double nearest;
            cv::minMaxLoc(zbuffer,&nearest);
            if(nearest<1.e6)return 1;
        }
        return count;
    }
    void project(){
        if(view.empty()||!scene.empty())return;
        projectContent();
        if(scene.empty()||(heat&&!coverageNote.empty()&&colored.empty()))return;
        int hits=visibleSamples();
        // Back out a pan or zoom that would lose the part, without
        // continuously rescaling it during a normal orbit. A layer change
        // may need a fresh fit if the previous detail is absent there.
        if(hits<12&&lastVisible){
            auto& old=*lastVisible;
            if(old.panX!=camera.panX||old.panY!=camera.panY||old.zoom!=camera.zoom||!hits){
                camera=old;projectContent();hits=visibleSamples();
            }
        }
        if(!hits){
            const bool map=heat&&!colored.empty();
            camera.frame(fused?uniform:map?colored:view,map&&focusPart?&inside:nullptr);
            projectContent();hits=visibleSamples();
        }
        if(!hits&&triangleFrame&&!zbuffer.empty()){
            // A planar scan viewed exactly side-on spans no pixel centers.
            // Show the projected edges, but never invent a picking depth.
            edgeProfile=drawEdgeProfile(scene,solid,faces,camera.R,
                camera.scale(scene.cols,scene.rows),camera.offset(scene.cols,scene.rows));
            if(edgeProfile)return;
        }
        if(hits>=72)lastVisible=camera;
        if(triangleFrame&&!picks.empty()){
            double scale=camera.scale(scene.cols,scene.rows);
            V offset=camera.offset(scene.cols,scene.rows);
            for(size_t i=0;i<picks.size();i++){
                auto q=camera.R*(picks[i]-meshCenter)*scale;
                cv::Point p(int(offset[0]+q[0]),int(offset[1]+q[1]));
                if(p.x<0||p.y<0||p.x>=scene.cols||p.y>=scene.rows)continue;
                if(!zbuffer.empty()&&q[2]+offset[2]>zbuffer.at<float>(p.y,p.x)+max(1.,.3*scale))continue;
                double s=dpi*scene.cols/(viewport.right-viewport.left);
                int r=max(3,cvRound(4*s));
                cv::circle(scene,p,r,{50,175,255,255},-1);
                cv::putText(scene,to_string(i+1),p+cv::Point(r+1,-r),0,.5*s,{70,200,255,255},max(1,cvRound(s)));
            }
        }
    }
    void paintBlock(HDC dc){
        auto& g=measurement;
        const auto gold=RGB(251,195,109);
        int x=viewport.left+u(28),end=viewport.right-u(28);
        int y=(viewport.top+viewport.bottom)/2-u(202);
        bool complete=g.sizes.size()==3;
        auto row=[&](int dy,int height,string text,HFONT face,COLORREF color){
            line(dc,{x,y+u(dy),end,y+u(dy+height)},text,face,color);
        };
        row(0,26,g.mesh?"MESH    /    FITTED PLANES":"REGISTERED POINTS    /    FITTED PLANES",small,accent);
        row(29,42,complete?"Block measurements":"Incomplete block check",title,fg);
        row(80,25,complete?"Reference block    25 x 50 x 75 mm":"Some faces could not be established. No reference assigned.",body,complete?quiet:gold);
        int left[]={x,x+(end-x)*23/100,x+(end-x)*39/100,x+(end-x)*55/100,
                    x+(end-x)*70/100,x+(end-x)*84/100,end};
        auto cell=[&](int col,int top,string text,HFONT face,COLORREF color){
            line(dc,{left[col],top,left[col+1]-u(4),top+u(36)},text,face,color,col?DT_RIGHT:DT_LEFT);
        };
        cell(0,y+u(113),"FEATURE  (mm)",small,quiet);cell(1,y+u(113),g.mesh?"MESH":"POINTS",small,quiet);
        cell(2,y+u(113),"VS REF",small,quiet);cell(3,y+u(113),"FLAT AREA",small,quiet);
        cell(4,y+u(113),"RANGE",small,quiet);cell(5,y+u(113),g.mesh?"POINTS":"GRIDS",small,quiet);
        const double nominal[]={25.,50.,75.};
        for(int i=0;i<int(g.sizes.size());i++){
            auto& d=g.sizes[i];int top=y+u(151+i*40);
            if(i%2==0)fill(dc,{x-u(8),top,end+u(6),top+u(36)},panel);
            cell(0,top,d.kind=="opposing faces"?"Opposing faces":"Height",body,fg);
            cell(1,top,plate::fmt(d.mm,3),body,fg);
            string delta="--";
            if(complete){
                double value=round(1000*d.mm)/1000-nominal[i];
                delta=(value>0?"+":string())+plate::fmt(value,3);
            }
            cell(2,top,delta,body,fg);
            cell(3,top,plate::fmt(d.minArea())+"%",body,d.minArea()<25?gold:fg);
            cell(4,top,plate::fmt(d.high-d.low,3),body,d.high-d.low>.05?gold:fg);
            if(g.mesh)cell(5,top,isfinite(d.pointFit)?plate::fmt(d.pointFit,3):"--",
                           body,abs(d.mm-d.pointFit)>.05?gold:fg);
            else cell(5,top,to_string(d.gridCount)+"/9",body,d.gridCount<9?gold:fg);
        }
        int at=277;
        if(!complete){
            at=159+int(g.sizes.size())*40;
            row(at,30,g.warnings.empty()?"Revisit missing flat faces.":g.warnings.front(),body,gold);
            at+=34;
        }
        if(g.undersideObserved){
            row(at,29,"Height from the scanned top and underside.",body,fg);
            row(at+29,28,"Check the landmarks. Pass alignment contributes to the height error.",small,quiet);
        }else if(isfinite(g.top)){
            row(at,29,g.support.usable?
                "Base from the surrounding plate, "+plate::fmt(g.support.z,3)+" mm relative to the markers.":
                "Height assumes a base flush with the markers. The plate was unclear.",body,g.support.usable?fg:gold);
            row(at+29,28,"The underside is hidden. The part must sit flat on the same surface.",small,quiet);
        }
        bool sparse=any_of(g.sizes.begin(),g.sizes.end(),[](auto& d){return d.minArea()<25;});
        if(g.markerP95>.5)row(at+61,29,"Uneven marker plane. Check the setup before relying on these values.",body,gold);
        else if(g.disagrees)row(at+61,29,"Mesh and points differ by over 0.05 mm. Revisit sparse faces.",body,gold);
        else if(complete&&g.mesh&&!isfinite(g.sizes.front().pointFit))
            row(at+61,29,"No matching point fit. Inspect the original scan.",body,gold);
        else if(sparse)row(at+61,29,"Few flat patches on some faces. Check the rims and chamfers.",body,gold);
        else if(complete)row(at+61,29,"Check critical dimensions against a physical measurement.",small,quiet);
        row(at+90,27,"Range shows variation across nine patch grids. Actual errors can be larger.",small,quiet);
    }
    void paint(HDC out){
        if(w<1||h<1)return;
        auto dc=backBuffer.prepare(out,w,h);
        if(inScan()){
            cv::Mat photo;shared_ptr<const guide::View> view;
            {lock_guard<mutex> lk(live->imageLock);photo=live->preview;view=live->monitor;}
            static const guide::View empty;
            dashboard.paint(dc,photo,view?*view:empty,job==Watching,live->record,live->stop);
            present(out,dc);
            return;
        }
        fill(dc,{0,0,w,h},bg);
        if(wizard!=Off){
            fill(dc,{side,0,w,h},panel);
            fill(dc,{u(22),u(26),u(26),u(52)},accent);
            line(dc,{u(39),0,side,u(78)},SF_NAME,title,fg);
            line(dc,{u(240),0,side-u(22),u(78)},wizard==BlockReview?"BLOCK CHECK":"GUIDED CALIBRATION",small,quiet,DT_RIGHT);
            line(dc,{side+u(20),u(12),w,u(65)},"INSPIRE 2",title,fg);
            line(dc,{side+u(20),u(63),w,u(99)},activeId=="factory"?"FACTORY GEOMETRY":activeId=="invalid"?"INVALID PROFILE":"LOCAL PROFILE",small,accent);
        }
        if(wizard==BlockReview){
            auto hint=[&](int y,string text,COLORREF color){line(dc,{side+u(20),u(y),w-u(8),u(y+27)},text,small,color);};
            hint(303,"READING THE FIT",accent);
            hint(339,"Flat area shows the observed",fg);
            hint(364,"fraction of the weaker face.",fg);
            hint(389,"Holes reduce this percentage.",fg);
            hint(435,"The reference sizes are used",quiet);
            hint(460,"only after fitting the faces.",quiet);
        }else if(wizard!=Off){
            auto hint=[&](int y,string s,COLORREF color){line(dc,{side+u(20),u(y),w-u(8),u(y+27)},s,small,color);};
            hint(303,"AUTOMATIC CAPTURE",accent);
            hint(339,"Keep the plate flat and still.",fg);
            hint(366,"Move only the scanner.",fg);
            hint(393,"Follow the height and tilt cues.",fg);
            hint(420,"Hold still until the bar fills.",fg);
            hint(472,"5 fit views   /   3 check views",quiet);
        }
        fill(dc,viewport,wizard==Off?bg:RGB(18,24,32));
        cv::Mat image;
        if(job==Camera||job==Watching){
            lock_guard<mutex> lk(live->imageLock);
            image=live->preview;note=live->status;
        }else if(wizard==Off&&!setupPage){project();image=scene;}
        int vw=viewport.right-viewport.left,vh=viewport.bottom-viewport.top;
        if(!image.empty()&&vw>0&&vh>0){
            BITMAPINFO bi{};auto &b=bi.bmiHeader;b.biSize=sizeof(b);b.biWidth=image.cols;b.biHeight=-image.rows;
            b.biPlanes=1;b.biBitCount=32;
            double s=min(vw/double(image.cols),vh/double(image.rows));
            int a=int(image.cols*s),d=int(image.rows*s);
            StretchDIBits(dc,viewport.left+(vw-a)/2,viewport.top+(vh-d)/2,a,d,0,0,image.cols,image.rows,
                image.data,&bi,DIB_RGB_COLORS,SRCCOPY);
        }else if(wizard==Off&&setupPage){}
        else if(wizard==BlockReview)paintBlock(dc);
        else if(wizard==Prepare||wizard==Review){
            int y=(viewport.top+viewport.bottom)/2-u(182);
            auto row=[&](string s,HFONT f,COLORREF color,int dy){
                line(dc,{u(49),y,side-u(36),y+u(38)},s,f,color);y+=u(dy);
            };
            if(wizard==Prepare){
                row("01     /     BEFORE YOU START",small,accent,48);
                row(resumePlate.views.empty()?"Check your calibration plate":"Paused after "+to_string(resumePlate.views.size())+" of 8 views",title,fg,64);
                row("Warm up the scanner for 10 minutes before starting.",body,fg,44);
                row("Lay the supplied plate flat, pattern up, in even light.",body,fg,44);
                row("Hold the scanner about 30 cm above the center.",body,fg,44);
                row("Point down at the plate and away from people.",body,fg,60);
                row("Begin activates the laser. Each view captures automatically.",small,quiet,30);
                row("No firmware changes. Only apply a profile after reviewing the checks.",small,quiet,30);
            }else{
                auto& t=live->routine;
                row("08 / 08     /     THREE INDEPENDENT CHECK VIEWS",small,accent,50);
                row(t.summary,title,fg,60);
                row(to_string(t.pitch)+" mm grid    /    Current and proposed residuals",body,quiet,45);
                row("Grid span per 100 mm       "+plate::fmt(t.before,3)+"  to  "+plate::fmt(t.after,3)+" mm",body,fg,42);
                row("Line alignment                     "+plate::fmt(t.lineBefore,3)+"  to  "+plate::fmt(t.lineAfter,3)+" px",body,fg,40);
                row(t.depth.available?
                    "Lasers to dot plane               "+plate::fmt(t.depth.before,3)+"  to  "+plate::fmt(t.depth.after,3)+" px":
                    "Lasers to dot plane               Insufficient dot coverage",body,t.depth.available?fg:quiet,46);
                row("These are plate checks. Verify part dimensions separately.",small,quiet,33);
                row(t.offer?"Apply affects future scans only. Done leaves settings unchanged.":"No validated improvement. Current settings remain active.",small,quiet,30);
            }
        }else{
            int cy=(viewport.top+viewport.bottom)/2;
            for(int i=-5;i<=5;i++){
                int x=side/2+u(i*11);
                fill(dc,{x,cy-u(96),x+u(2),cy-u(40)},i%2?RGB(42,113,110):accent);
            }
            line(dc,{0,cy-u(14),side,cy+u(28)},job==Camera?"Connecting scanner...":"Parallel laser scanning",title,fg,DT_CENTER);
            string guide=storageGap?"RAM only. Free "+to_string((storageGap+999999)/1000000)+" MB for automatic saving.":"Start a preview or open a saved capture.";
            line(dc,{0,cy+u(28),side,cy+u(68)},wizard==Guiding?"Keep the pattern facing the scanner.":guide,body,quiet,DT_CENTER);
        }
        if(wizard==Off&&!setupPage&&!view.empty()&&!image.empty()){
            if(heat&&!coverageNote.empty()&&colored.empty()){
                int cy=(viewport.top+viewport.bottom)/2;
                line(dc,{0,cy-u(40),side,cy},"No repeated coverage yet",title,fg,DT_CENTER);
                line(dc,{0,cy,side,cy+u(40)},"Choose Points to inspect the recorded returns.",body,quiet,DT_CENTER);
            }
            if(!lasso.active)paintViewTools(dc);
            if(lasso.active&&lasso.path.size()>1){
                vector<POINT> poly;
                for(auto q:lasso.path)poly.push_back({viewport.left+q.x,viewport.top+q.y});
                auto pen=CreatePen(PS_SOLID,max(2,u(2)),RGB(102,189,255));
                auto prev=SelectObject(dc,pen);
                if(lasso.selected()){
                    auto brush=CreateHatchBrush(HS_BDIAGONAL,RGB(70,145,213));
                    auto old=SelectObject(dc,brush);SetBkMode(dc,TRANSPARENT);
                    Polygon(dc,poly.data(),int(poly.size()));
                    SelectObject(dc,old);DeleteObject(brush);
                }else Polyline(dc,poly.data(),int(poly.size()));
                SelectObject(dc,prev);DeleteObject(pen);
            }
        }
        if(wizard==Off){
            paintPage(dc);
            string message=note;
            if(lasso.active)message=lasso.selected()?"Delete removes points through all depths. Esc cancels.":note;
            else if(job==Idle&&meshVisible()&&saved.samples&&message==meshSummary())
                message=to_string(faces.size())+" triangles   /   "+builtWith.surface();
            else if(job==Idle&&setupPage&&message==objects[scanObject].hint)message="";
            string info=unsaved?"Unsaved scan in RAM":setupPage?
                (storageGap?"RAM only. Save before closing.":"Preview activates the laser."):label;
            if(message==info)message.clear();
            if(!setupPage&&advanced&&meshVisible()){
                info=unsaved?info:meshChecks();
            }
            int left=setupPage?u(370):u(15),split=w-u(260);
            line(dc,{left,h-u(29),split-u(8),h-u(2)},message,small,lasso.active?fg:quiet);
            line(dc,{split,h-u(29),w-u(15),h-u(2)},info,small,unsaved||storageGap&&setupPage?RGB(255,202,109):quiet,DT_RIGHT);
            present(out,dc);return;
        }
        line(dc,{u(22),h-u(85),side-u(14),h-u(46)},note,body,fg);
        line(dc,{u(22),h-u(46),side-u(12),h-u(9)},wizard==BlockReview?
             "Block check   /   The scan, mesh and calibration are unchanged.":
             "Plate check   /   Local settings only   /   Cancel leaves the previous profile in place",small,quiet);
        present(out,dc);
    }

    void display(Mesh *ready=nullptr,bool compare=false){
        updateAxes();
        if(compare){
            swap(current,other.mesh);swap(builtWith,other.recipe);swap(picks,other.picks);
            swap(relief,other.lighting);
            draft=builtWith;showingB=!showingB;
        }else{
            // Keep exactly one alternative, with its own landmarks. A new
            // recording, pass alignment or imported PLY invalidates both.
            if(ready&&saved.samples&&!faces.empty()){
                other={move(current),builtWith,move(picks),move(relief)};
                showingB=!showingB;
            }else{
                other=MeshAlternative{};showingB=false;
            }
            picks.clear();
            relief={};
            current=ready?move(*ready):Mesh{};
            baseFile=saved.samples?fs::path{}:baseRecording(current.file);
            builtWith=draft;
        }
        exported=!current.file.empty();
        const auto* mesh=ready||compare?&current.points:nullptr;
        renderer.clear();
        if(!mesh||!saved.samples){
            pointLight={};selectedFocus=selectedPlate=false;
            uniform.clear();spaced=SpacedCloud{};
            homeRotation=M::eye();
            homeUp={0,-1,0};
            colored.clear();colors.clear();inside.clear();anchors.clear();coverageNote.clear();
            coverageLight={};
            focus=PartFocus{};focusPart=false;includePlate=false;
        }
        optional<View3D> opening;
        const bool rebuilding=mesh&&saved.samples&&!view.empty();
        auto previous=camera;
        setupPage=false;advanced=false;heat=!mesh;fused=false;
        reset();view.clear();solid.clear();zbuffer.release();
        if(!saved.samples&&!mesh)return;
        V center{};
        if(mesh&&!saved.samples){
            for(auto p:*mesh)center+=V(p);
            center*=1./mesh->size();
        }else center=meanPt(saved.world);
        // All review layers keep the same origin, even across a rebuild.
        meshCenter=evidenceCenter=center;
        if(mesh){
            if(!faces.empty()){
                solid.reserve(mesh->size());
                for(auto p:*mesh)solid.emplace_back(V(p)-center);
                if(!saved.samples)homeRotation=MeshDisplay::home(solid,faces,homeUp);
            }
            for(size_t i=0;i<mesh->size();i+=1+mesh->size()/200000)
                view.emplace_back(V((*mesh)[i])-center);
            if(faces.empty())pointLight.build(view,.5);
        }else{
            int i=0,step=1+saved.samples/180000;
            for(auto &frame:saved.frames)for(auto p:frame.xyz)
                if(i++%step==0)view.emplace_back(frame.pose(V(p))-center);
            const auto& map=live->coverage;
            evidenceCenter=center;
            focus.detect(map,saved.object==1||saved.object==2);
            focusPart=focus.automatic&&saved.object!=4&&saved.object!=5;
            vector<int> ids;
            for(int i=0;i<int(map.cells.size());i++){
                const auto& c=map.cells[i];
                if(c.frames<2)continue;
                ids.push_back(i);
                inside.push_back(focus.contains(V(c.mean)));
                anchors.push_back(inside.back()&&c.blue());
                colored.emplace_back(V(c.mean)-center);
                colors.push_back(Coverage::gradient(c.support()));
            }
            coverageNote="Support "+to_string(map.mapScore())+
                " / 100   /   "+to_string(map.cells.size())+
                " seen";
            if(map.sweep.frames)coverageNote+="   /   "+to_string(map.sweep.count)+" of 24 directions";
            coverageNote+=map.limited?"   /   Map full":"   /   Gold needs more angles";
            if(!map.limited)coverageNote="Recorded returns   /   "+coverageNote;
            if(map.missingFits)coverageNote="Marker errors unavailable. Repeat support unavailable for affected cells.";
            // A few stray gold hits far above a part can move the orbit
            // center well off its surface. Use confirmed extents for Fit
            // only on a well-covered main part. Keep every gold dot.
            int onPart=int(count(inside.begin(),inside.end(),1));
            if(!onPart)focusPart=false;
            // For a single part, open on the well-observed returns. This
            // only sets the initial camera. Fit view still shows the full
            // selected area, including weak returns for cleanup.
            if(!focusPart&&!rebuilding&&saved.object<4&&!focus.mask.empty()&&
               count(anchors.begin(),anchors.end(),1)>=max<size_t>(300,colored.size()/5)){
                opening.emplace().frame(colored,&anchors);
            }
            if(count(anchors.begin(),anchors.end(),1)<max(120,onPart*2/3))
                anchors.clear();
            coverageLight.build(colored,.5);
            homeRotation=coverageLight.home(map,ids,focusPart?&inside:nullptr);
            if(map.plate)homeUp=map.normal;
            if(colored.empty())coverageNote="Single sightings are hidden in Coverage.";
            live->coverage=Coverage{};
        }
        if(rebuilding)camera=previous;
        else{
            fitSaved();
            if(opening&&opening->zoom>camera.zoom&&opening->zoom<=camera.zoom*3){
                camera.pivot=opening->pivot;camera.zoom=opening->zoom;
            }
        }
        label=unsaved?"RAM only   /   Unsaved scan":saved.samples?saved.base.filename().string():current.file.filename().string();
    }
    // Build off to the side so a rejected file cannot leave a partially
    // merged session or invalidate the user's current mesh.
    void combineFiles(const fs::path& path){
        auto paths=move(additions);
        additions.clear();
        if(paths.empty())paths.push_back(path);
        auto included=sources;
        Capture merged=saved;
        for(auto& source:paths){
            auto canonical=fs::canonical(source);
            for(auto& existing:included){
                error_code ec;
                if(existing==canonical||fs::equivalent(existing,canonical,ec))
                    throw runtime_error("This scan is already in the project.");
            }
            auto extra=loadSource(canonical);
            if(merged.samples>64000000-extra.samples)throw runtime_error("Combined scan is too large. Try fewer files.");
            if(merged.markerModel==2&&extra.markerModel==0)recoverDiscPivot(extra);
            alignment.append(merged,move(extra),firstFile,nextFile);
            included.insert(canonical);
        }
        live->coverage.rebuild(merged);
        saved=move(merged);sources=move(included);
    }
    Mesh result;
    void start(Job next,fs::path path={},bool legacyDiscs=false,fs::path editFile={}){
        if(job!=Idle)return;
        stopMotion();
        cancelMouse();
        if(next==Loading&&path.extension()==L".ply")next=Viewing;
        live=make_unique<Live>();live->turntable=table;live->data.preset=alt?2:1;
        live->data.autoSurface=next==Camera&&wizard==Off;
        live->data.object=scanObject;
        if(next==Camera&&wizard==Off){live->seconds=0;live->temporary=storageGap>0;}
        if(wizard==Guiding){
            live->calibrate=true;live->turntable=false;live->data.preset=1;
            live->routine=move(resumePlate);resumePlate=plate::Routine{};
        }
        job=next;
        if(job==Camera)label=alt?"Alternate   /   USB":"Parallel   /   USB";
        note=next==Meshing?"Building mesh on GPU...":next==Adding?"Matching markers and checking surfaces...":next==Loading?"Reading capture...":"Connecting...";
        if(next==Saving)note="Saving scan...";
        if(next==Sampling)note=draft.recordedDepth||draft.evidence==MeshEvidence::All?"Spacing the points in memory...":"Checking depth across views and spacing the points...";
        if(next==WritingPoints)note="Saving point cloud...";
        if(next==WritingMesh)note="Saving the previewed triangles...";
        if(next==Measuring)note="Fitting flat faces and checking the support under the block...";
        buttons();SetTimer(win,1,55,nullptr);
        restoredRecipe.reset();settingsNotice.clear();
        worker=thread([this,path,next,legacyDiscs,recipe=draft,editFile]{
            try{
                if(next==Camera){capture(*live);return;}
                if(next==Sampling){
                    pendingCloud.build(saved,spacing,includePlate,focusPart?&focus:nullptr,recipe.evidence,recipe.recordedDepth);
                    pendingLight.build(pendingCloud.xyz,spacing);
                }
                else if(next==WritingPoints)spaced.write(saved,outputDir,StorageUse::Desktop);
                else if(next==WritingMesh){
                    if(offlineTest)throw runtime_error("Cannot save during viewer check");
                    current.write(saved,StorageUse::Desktop);
                    // The export budget includes 5 KB for the header and
                    // settings. A sidecar failure cannot undo a saved PLY.
                    if(lasso.history.empty()&&sources.size()==1&&saved.markerModel!=2){
                        try{
                            if(baseRecording(current.file)==*sources.begin())
                                settingsNotice=MeshRecord::write(current.file,recipe,saved)?
                                    "   /   Settings saved":"   /   Could not save settings";
                        }catch(const exception&){settingsNotice="   /   Could not save settings";}
                    }
                }
                else if(next==Saving)saveCapture(saved,outputDir,StorageUse::Desktop);
                else if(next==Measuring)measurement=gauge::check(saved,measureMesh?&solid:nullptr,
                                                              measureMesh?&faces:nullptr,meshCenter);
                else if(next==Viewing)result=readMesh(path);
                else if(next==Adding){
                    combineFiles(path);
                }else if(next==Loading){
                    Capture loaded=loadSource(path);
                    if(legacyDiscs)recoverDiscPivot(loaded);
                    if(!editFile.empty()){
                        restoredRecipe=MeshRecord::read(editFile,loaded);
                        settingsNotice=restoredRecipe?"Saved mesh settings restored.":"Using the base scan preset.";
                    }
                    live->data=move(loaded);live->coverage.rebuild(live->data);
                }
                else if(next==Meshing)result=recipe.preview(saved);
            }catch(exception &e){live->failure=e.what();}
            live->done=true;
        });
    }
    bool pendingWork()const{
        return lasso.active||!lasso.history.empty()||unsaved||!picks.empty()||!other.picks.empty()||changed()||sources.size()>1||
               (saved.samples&&((!faces.empty()&&!exported)||(other.available()&&other.mesh.file.empty())));
    }
    void watch(int cmd=0){
        if(offlineTest||wizard!=Off)return;
        if(job!=Idle && job!=Watching)return;
        if(job==Idle&&(pendingWork()||dragButton||!IsWindowEnabled(win)))return;
        string name;
        int state=feed.read(*live,name,cmd);
        if(!state){
            feed.close();
            // An agent may explicitly queue a finished local export. Only
            // the first idle window consumes the request. Never execute paths.
            auto request=stateDir/"show.txt";
            ifstream file(request);string name;
            if(file&&getline(file,name)){
                file.close();error_code ec;
                if(fs::remove(request,ec)&&name.size()<120&&name.find("Laser_")==0&&name.find("_mesh_")!=string::npos&&
                   name.find_first_not_of("Lasermh_0123456789")==string::npos)
                    start(Viewing,outputDir/(name+".ply"));
            }
            return;
        }
        if(state==1){
            if(job==Idle){
                originalTable=table;originalAlt=alt;
                job=Watching;SetTimer(win,1,90,nullptr);
            }
            table=live->turntable;alt=live->data.preset==2;
            label="Shared   /   "+feed.session;
        }else{
            feed.close();KillTimer(win,1);job=Idle;table=originalTable;alt=originalAlt;
            note=state==3?"Shared scanner disconnected":live->status;
            live->preview.release();live->monitor.reset();
            label=saved.samples?saved.base.filename().string():"Camera offline";
            if(name.find("Laser_")==0&&name.find_first_not_of("Laser_0123456789")==string::npos)
                start(Loading,outputDir/(name+".npz"));
        }
        buttons();InvalidateRect(win,nullptr,FALSE);
    }
    void tick(){
        if(job==Watching){watch();return;}
        if(job==Idle)return;
        if(live->done){
            worker.join();KillTimer(win,1);
            bool previewLoaded=previewOnLoad&&job==Loading&&live->data.samples&&live->failure.empty();
            previewOnLoad=false;
            if(wizard==Guiding){
                wizard=live->routine.complete()&&live->failure.empty()?Review:Off;
                note=live->status;label=saved.samples?saved.base.filename().string():"Camera offline";
                if(!closing&&wizard==Off&&live->failure.empty()&&live->data.duration>=live->seconds){
                    resumePlate=move(live->routine);resumePlate.hold.clear();
                    wizard=Prepare;note="Time limit reached. Capture stopped. "+resumePlate.guidance;
                }
            }else if(job==Camera||job==Loading){
                if(live->data.samples){
                    unsaved=job==Camera&&(live->temporary||live->data.base.empty()||!live->failure.empty());
                    if(unsaved){closing=false;live->data.base.clear();}
                    lasso=ScanLasso{};saved=move(live->data);sources.clear();
                    if(!saved.base.empty())sources.insert(saved.base.wstring()+L".npz");
                    captureDefaults=MeshRecipe(saved.object>=0?saved.object:0);
                    draft=restoredRecipe.value_or(captureDefaults);
                    if(job==Camera&&draft.canFitWidth())draft.precisionMode=true;
                    display();
                    note=job==Camera?live->status:(saved.profile=="replay"?"Re-tracked in memory   /   ":string("Opened "))+to_string(saved.samples)+" samples";
                    if(job==Loading&&heat)note=to_string(saved.samples)+" samples";
                    if(!settingsNotice.empty())note=settingsNotice+" Select Preview mesh to rebuild.";
                    if(saved.markerModel==2)note+="   /   6 mm marker correction in memory";
                    if(job==Camera&&table&&!saved.table)note+="   /   Axis fit unavailable";
                    if(job==Camera&&!unsaved&&live->failure.empty()&&!live->full)note="Scan saved";
                }else{
                    label=saved.samples?saved.base.filename().string():"Camera offline";
                    note=live->status;
                }
            }else if(job==Sampling){
                if(live->failure.empty()){
                    bool areaChanged=uniform.empty()?includePlate:selectedFocus!=focusPart||selectedPlate!=includePlate;
                    spaced=move(pendingCloud);selectedFocus=focusPart;selectedPlate=includePlate;
                    uniform.clear();uniform.reserve(spaced.xyz.size());
                    for(auto p:spaced.xyz)uniform.push_back(P(V(p)-evidenceCenter));
                    pointLight=move(pendingLight);
                    advanced=advanced&&fused;fused=true;heat=false;scene.release();zbuffer.release();
                    if(areaChanged)fitSaved(true);
                    if(spaced.depth.ranges.unsupported)note=to_string(spaced.eligible-spaced.depth.ranges.unsupported)+
                        " measurements used   /   "+to_string(spaced.depth.ranges.unsupported)+" weak returns skipped before spacing";
                    else if(!spaced.evidence.reason.empty())note=spaced.evidence.reason+". Original area selection kept.";
                    else if(spaced.evidence.applied)note=to_string(spaced.eligible)+" of "+to_string(spaced.evidence.tested)+
                        " measurements supported   /   "+to_string(spaced.evidence.verified)+" in blue cells";
                    else note=focusPart?"All measurements on the main part.":spaced.plate?"Points above the marker plate.":"Full scene, including the support.";
                }else if(!uniform.empty()){
                    spacing=spaced.distance;includePlate=selectedPlate;focusPart=selectedFocus;
                    if(fused){draft.evidence=spaced.evidence.mode;draft.recordedDepth=draft.evidence==MeshEvidence::Adaptive&&!spaced.depth.enabled;}
                }
            }else if(job==WritingPoints){
                if(live->failure.empty())note="Saved "+spaced.file.filename().string();
            }else if(job==WritingMesh){
                if(live->failure.empty()){
                    exported=true;
                    note="Saved "+current.file.filename().string()+settingsNotice;
                }
            }else if(job==Saving){
                if(live->failure.empty()){
                    unsaved=false;sources={saved.base.wstring()+L".npz"};
                    label=saved.base.filename().string();note=saved.savedLabel()+". You can now export points or a mesh.";
                }else saved.base.clear();
            }else if(job==Measuring){
                if(live->failure.empty()){
                    wizard=BlockReview;
                    note=unsaved?"Unsaved scan in RAM":saved.base.filename().string();
                }
            }else if(job==Viewing){
                if(live->failure.empty()){
                    lasso=ScanLasso{};unsaved=false;saved=Capture{};sources.clear();display(&result);
                    note=to_string(faces.size())+" triangles   /   "+to_string(current.components)+
                        (current.components==1?" piece   /   ":" pieces   /   ")
                        +to_string(current.boundary)+" open edges   /   "+to_string(current.nonmanifold)+" non-manifold edges";
                    if(faces.empty())note=to_string(current.points.size())+" registered points";
                }
            }else if(job==Adding){
                if(live->failure.empty()){
                    display();ostringstream msg;
                    if(alignment.byPart)draft.crop=captureDefaults.crop=1;
                    msg<<sources.size()<<" scans combined";
                    if(sources.size()==2)msg<<"   /   "<<plate::fmt(alignment.rms,2)<<" mm RMS   /   "<<int(alignment.overlap*100)<<"% overlap";
                    if(!alignment.checks.empty()){
                        auto& fit=alignment.checks.back();
                        if(fit.part&&fit.applied)msg<<"   /   Part fit  "<<int(round(100*fit.covered1))<<"% within 0.20 mm";
                        else if(fit.applied)msg<<"   /   Surface check  "<<fit.old50<<" to "<<fit.new50<<" mm";
                        else msg<<"   /   Initial alignment kept. "<<fit.reason;
                    }
                    note=msg.str();
                }
            }else if(live->failure.empty()){
                display(&result);
                note=meshSummary();
            }
            if(job==Meshing&&!live->failure.empty()&&!faces.empty()){
                if(!fused)draft=builtWith;
                live->failure+=fused?" Existing mesh unchanged.":" Previous preview and settings restored.";
            }
            job=Idle;checkSpace();
            if(!live->failure.empty()){note=live->failure;closing=false;}
            if(closing){DestroyWindow(win);return;}
            if(previewLoaded){start(Meshing);return;}
            for(int n:{ScanTab,ReviewTab,Options,ShowPoints,ShowMesh,Heat})InvalidateRect(item(n),nullptr,FALSE);
        }
        buttons();InvalidateRect(win,nullptr,FALSE);
    }
    inline static const char* fitNames[]={"Standard","Robust","Incidence","Balanced"};
    static string compareLabel(const MeshRecipe& r,const MeshRecipe& other){
        const char* names[]={"Everyday","Small","Metal","Dark","Multiple","Large"};
        if(r.object!=other.object)return names[r.object];
        if(r.featureMM!=other.featureMM)return r.featureMM?plate::fmt(r.featureMM,2)+" detail":"Auto detail";
        if(r.pitch!=other.pitch)return plate::fmt(gridSpacing[r.pitch],2)+" mm";
        if(r.evidence!=other.evidence||r.recordedDepth!=other.recordedDepth)
            return r.recordedDepth?"Recorded":r.evidenceName();
        if(r.surface()!=other.surface())return r.surface();
        if(r.support!=other.support)return "Support "+plate::fmt(r.support,1);
        if(r.estimator!=other.estimator)return fitNames[r.estimator];
        if(r.confidence!=other.confidence)return to_string(int(100*r.confidence))+"%";
        if(r.onePiece!=other.onePiece)return r.onePiece?"Largest":"All pieces";
        if(r.repeat!=other.repeat)return r.repeat=="views"?"Angles":r.repeat=="passes"?"Passes":"Optional";
        const char* area[]={"No crop","R64","R45","Main","Auto"};
        return area[r.crop];
    }
    void stage(const MeshRecipe& next){
        if(!saved.samples||job!=Idle)return;
        draft=next;
        if(!draft.validWidth())draft.featureMM=0;
        if(!draft.canFitWidth())draft.precisionMode=false;
        if(fused){
            if(draft.evidence!=spaced.evidence.mode||
               (draft.evidence==MeshEvidence::Adaptive&&(!draft.recordedDepth)!=spaced.depth.enabled))
                start(Sampling);
            return;
        }
        if(changed()&&!heat)
            note="Showing "+previewTitle()+"   /   "+(cached()?"View mesh to switch to the other preview.":"Update preview to apply changes.");
        else if(currentMesh()&&!heat)note=meshSummary();
        else note=draft.title()+"   /   "+plate::fmt(gridSpacing[draft.pitch],2)+" mm   /   "+draft.surface()+
                  "   /   "+draft.evidenceName()+"   /   Original scan unchanged";
    }
    void showPreview(){
        if(!saved.samples)return;
        if(cached())display(nullptr,true);
        else if(!currentMesh()){
            if(replacesPicks()&&!offlineTest){
                wstring message=wstring(L"Preview ")+(showingB?L"A":L"B")+
                    L" has unsaved landmark picks. Replace that preview and discard its picks?\n\n"
                    L"Choose No to keep both previews. Use Undo changes, then C to return to the landmarks.";
                if(MessageBoxW(win,message.c_str(),L"Replace preview?",MB_YESNO|MB_DEFBUTTON2|MB_ICONWARNING)!=IDYES)
                    return;
            }
            start(Meshing);return;
        }
        heat=fused=advanced=false;scene.release();zbuffer.release();
        note=meshSummary();
    }
    void act(int id){
        if(id==RemoveSelected||id==UndoCut){editCloud(id==UndoCut);return;}
        if(id==Lasso&&canCut()){
            stopMotion();cancelMouse();advanced=false;lasso.clear();lasso.active=!lasso.active;
            note=lasso.active?"Drag around unwanted points. Delete cuts through all depths.":"";
            buttons();InvalidateRect(win,nullptr,FALSE);return;
        }
        if(lasso.active){cancelMouse();lasso.exit();}
        if(id==Reset&&inScan()){fitView();return;}
        if(wizard!=Off&&id!=Folder){
            if(id==Stop){if(job==Camera)live->stop=true;else {wizard=Off;resumePlate=plate::Routine{};note="Ready";}}
            else if(id==Preview&&wizard==BlockReview&&job==Idle&&!faces.empty()){
                measureMesh=!measureMesh;wizard=Off;start(Measuring);
            }
            else if(id==Preview&&wizard==Prepare){wizard=Guiding;start(Camera);}
            else if(id==Preview&&wizard==Review&&live->routine.offer){
                if(Correction::read(appDir,stateDir).id!=live->routine.previous)
                    throw runtime_error("Active profile changed. Repeat the check.");
                live->routine.candidate.save(appDir,stateDir);refreshProfile();
                note="Local calibration applied to future scans.";wizard=Off;
            }else if(id==Table&&wizard==Prepare){
                fs::remove(Correction::path(stateDir));refreshProfile();note="Factory geometry restored.";
            }
        }else if(id==Folder){
            fs::create_directories(outputDir);
            ShellExecuteW(win,L"open",outputDir.c_str(),nullptr,nullptr,SW_SHOWNORMAL);
        }else if(job==Watching){
            if(id==Stop)watch(3);
            if(id==Record)watch(live->record?2:1);
        }else if(job==Camera){
            if(id==Record&&!live->stop)live->record=!live->record;
            if(id==Stop)live->stop=true;
        }else if(job==Idle){
            if(id>=Card0&&id<=Last){
                choose(scanChoices[id-Card0]);for(int i=Card0;i<=Last;i++)InvalidateRect(item(i),nullptr,FALSE);
            }
            auto next=draft;
            switch(id){
            case ObjectMenu:{
                const char* description[]={"automatic plate removal","main footprint, finer grid",
                    "main footprint, lower support","main footprint, softer weighting",
                    "keep separate parts","full scene, wider grid"};
                vector<string> labels;
                for(int i=0;i<int(size(objects));i++){
                    auto& o=objects[i];
                    labels.push_back(string(o.title)+"    /    "+plate::fmt(gridSpacing[o.grid],2)+" mm, "+
                                     description[i]+(i==saved.object?"    (captured)":""));
                }
                int selected=selectItem(id,labels,draft.modified()?-1:draft.object);
                if(selected>=0){
                    MeshRecipe chosen(selected);
                    chosen.precisionMode=draft.precisionMode&&chosen.canFitWidth();
                    stage(chosen);
                }
                break;
            }
            case Restore:stage(captureDefaults);break;
            case Revert:if(changed())stage(builtWith);break;
            case OpenBase:
                if(!saved.samples&&!baseFile.empty()&&discardOK())start(Loading,baseFile,false,current.file);
                break;
            case SlotA:case SlotB:
                if(meshVisible()&&other.available()&&!changed()&&showingB!=(id==SlotB)){
                    draft=other.recipe;showPreview();
                }
                break;
            case ScanTab:stopMotion();setupPage=true;note="";break;
            case ReviewTab:
                stopMotion();setupPage=false;
                if(meshVisible()&&saved.samples)stage(draft);
                else note=unsaved?"Unsaved scan in RAM":label;
                break;
            case Options:advanced=!advanced;break;
            case ShowMesh:showPreview();break;
            case Heat:
                heat=true;fused=advanced=false;scene.release();zbuffer.release();
                note=coverageNote;
                break;
            case ShowPoints:
                if(uniform.empty()||focusPart!=selectedFocus||includePlate!=selectedPlate||draft.evidence!=spaced.evidence.mode||
                   (draft.evidence==MeshEvidence::Adaptive&&(!draft.recordedDepth)!=spaced.depth.enabled))start(Sampling);
                else{fused=true;heat=false;advanced=false;scene.release();zbuffer.release();note="Spaced points. The original samples remain available.";}
                break;
            case Spacing:{
                double choices[]={.05,.10,.20,.35,.50,.65,1.,2.};
                vector<string> labels;int selected=0;
                for(int i=0;i<int(size(choices));i++){
                    labels.push_back(plate::fmt(choices[i],2)+" mm"+(i==4?"   /   Standard":""));
                    if(choices[i]==spacing)selected=i;
                }
                int n=selectItem(id,labels,selected);
                if(n>=0&&n!=selected){spacing=choices[n];start(Sampling);}
                break;
            }
            case ExportPoints:start(WritingPoints);break;
            case IncludePlate:{
                vector<string> labels{"Above marker plate"};
                if(!focus.mask.empty())labels.push_back("Main part only");
                if(fused)labels.push_back("Full scene with plate");
                int n=selectItem(id,labels,focusPart?1:fused&&includePlate?int(labels.size()-1):0);
                if(n>=0){
                    focusPart=n==1&&!focus.mask.empty();
                    includePlate=fused&&n==int(labels.size()-1)&&!focusPart;
                    if(fused)start(Sampling);
                    else{fitSaved(true);note=focusPart?"Showing the main part only.":"Showing all observed areas above the plate.";}
                }
                break;
            }
            case BlockCheck:
                if(saved.samples){measureMesh=!heat&&!fused&&!faces.empty();start(Measuring);}
                break;
            case Calibrate:stopMotion();refreshProfile();wizard=Prepare;note="Ready when the scanner is warm.";break;
            case Repeat:{
                int n=selectItem(id,{"Optional    -    normal filtering",
                    "Two angles    -    require at least 2 degrees of separation",
                    "Two passes    -    needs a second aligned scan"},draft.repeat=="off"?0:draft.repeat=="views"?1:2);
                if(n==2&&sources.size()<2){note="Add a second aligned pass before requiring two passes.";break;}
                if(n>=0){next.repeat=n==0?"off":n==1?"views":"passes";stage(next);}
                break;
            }
            case Preset:{
                int n=selectItem(id,{"Parallel lines    -    default exposure","Alternate lines    -    alternate exposure"},alt?1:0);
                if(n>=0){
                    alt=n==1;
                    note="Surface detection is automatic in both laser modes.";
                }
                break;
            }
            case Fusion:{
                int before=draft.precisionMode?4:!draft.blend?3:draft.refineFrames?2:draft.detail?0:1;
                int n=selectItem(id,{"Fine detail    -    check depth across views and fit the mesh",
                    "Fast    -    use recorded depths and skip the final fit",
                    "Fine + align    -    also check for motion between frames",
                    "Raw rays    -    skip local plane fitting",
                    "Precision    -    combine repeated measurements from different angles"},before);
                if(n<0||n==before)break;
                if(n==5)next.onePiece=!next.onePiece;
                else{
                    next.blend=n!=3;next.detail=n==0||n==2||n==4;next.refineFrames=n==2;
                    next.precisionMode=n==4;
                    if(next.precisionMode&&!next.canFitWidth()){
                        next.evidence=MeshEvidence::Adaptive;next.recordedDepth=false;
                    }
                }
                stage(next);break;
            }
            case Table:{
                int n=selectItem(id,{"Free movement    -    change angle during the scan","Fixed scanner    -    turntable rotates steadily"},table?1:0);
                if(n>=0)table=n==1;
                break;
            }
            case Crop:{
                int n=selectItem(id,{"No crop    -    keep the full scene",
                    "Plate    -    64 mm radius, 96 mm high",
                    "Small plate    -    45 mm radius, 54 mm high",
                    "Main footprint    -    isolate one part above the plate",
                    "Automatic    -    remove the plate only when detected"},draft.crop);
                if(n>=0){next.crop=n;stage(next);}break;
            }
            case Evidence:{
                int previous=draft.recordedDepth?3:int(draft.evidence);
                int n=selectItem(id,{"Adaptive    -    combine views and retain supported edges",
                    "Blue only    -    require strong repeat observations",
                    "All returns    -    use original measurements, including weak hits",
                    "Recorded depth    -    skip stereo and range checks"},previous);
                if(n>=0&&n!=previous){
                    next.recordedDepth=n==3;
                    next.evidence=next.recordedDepth?MeshEvidence::Adaptive:MeshEvidence::Mode(n);
                    stage(next);
                }
                break;
            }
            case Feature:{
                if(!draft.canFitWidth())break;
                vector<string> menu{"Smallest detail    -    Auto"};
                for(size_t i=1;i<size(featureWidths);i++){
                    double mm=featureWidths[i];
                    int grid=featureGrid(draft.pitch,mm);
                    string desc=grid!=draft.pitch?"switch to "+plate::fmt(gridSpacing[grid],2)+" mm grid":
                        i==1?"very fine relief":i==2?"fine grooves":i==3?"medium features":"broader surfaces";
                    menu.push_back(plate::fmt(mm,2)+" mm    -    "+desc);
                }
                int n=selectItem(id,menu,featureIndex(draft.featureMM));
                if(n>=0){
                    next.featureMM=featureWidths[n];next.pitch=featureGrid(next.pitch,next.featureMM);
                    stage(next);
                    if(n)note="Target detail width "+plate::fmt(next.featureMM,2)+" mm. Requires enough views and local samples.";
                }
                break;
            }
            case Pitch:{
                int n=selectItem(id,{"0.12 mm    -    finest grid","0.20 mm    -    standard grid",
                    "0.35 mm    -    coarser grid","0.50 mm    -    larger objects"},draft.pitch);
                if(n>=0){
                    next.pitch=n;stage(next);
                    if(!next.validWidth())note="Width reset to Auto. Choose a finer grid for that detail size.";
                }
                break;
            }
            case Support:{
                const float values[]={1,1.5f,2,3,4};
                int n=selectItem(id,{"1.0    -    keep more weak areas","1.5    -    light filtering",
                    "2.0    -    standard filtering","3.0    -    stronger filtering","4.0    -    strict, may leave holes"},
                    int(find(begin(values),end(values),draft.support)-begin(values)));
                if(n>=0){next.support=values[n];stage(next);}break;
            }
            case FitMethod:{
                int n=selectItem(id,{"Standard    -    local plane fit","Robust    -    reduce outliers",
                    "Incidence    -    reduce grazing angles","Balanced    -    weigh agreement between views"},draft.estimator);
                if(n>=0){next.estimator=n;stage(next);}break;
            }
            case Weight:{
                int n=selectItem(id,{"0%    -    uniform weight","25%    -    light confidence weighting",
                    "50%    -    moderate confidence weighting","75%    -    strong confidence weighting",
                    "100%    -    full confidence weighting"},int(draft.confidence*4));
                if(n>=0){next.confidence=n*.25;stage(next);}break;
            }
            case Preview:
                if(!discardOK())break;
                checkSpace();start(Camera);break;
            case Reset:fitView();break;
            case SavePicks:
                if(picks.size()<4){note="Select four or more well-separated common points.";break;}
                {
                    ensureSpace(outputDir,4096,StorageUse::Desktop);
                    auto path=outputDir/(stamp()+"_picks.xyz");
                    ofstream out(path);out.exceptions(ios::badbit|ios::failbit);
                    for(auto p:picks)out<<setprecision(10)<<p[0]<<" "<<p[1]<<" "<<p[2]<<"\n";
                    out.close();note="Saved "+path.filename().string();
                    picks.clear();scene.release();
                }
                break;
            case Build:
                if(!currentMesh()||!meshVisible())showPreview();
                else if(!previewOnly&&!unsaved)start(WritingMesh);
                break;
            case Add:case Load:{
                if(id==Add&&unsaved){start(Saving);break;}
                if(id==Add&&!offlineTest&&(!picks.empty()||!other.picks.empty())&&
                   MessageBoxW(win,L"Combining scans clears unsaved landmark picks. Continue?",L"Combine scans",
                               MB_YESNO|MB_DEFBUTTON2|MB_ICONWARNING)!=IDYES)break;
                bool manual=id==Add&&(GetKeyState(VK_CONTROL)&0x8000);
                bool legacyDiscs=id==Load&&(GetKeyState(VK_SHIFT)&0x8000);
                alignment=Alignment{};
                alignment.tryRefine=id==Add&&(GetKeyState(VK_SHIFT)&0x8000);
                if(id==Add&&!manual&&!alignment.tryRefine){
                    int mode=selectItem(id,{"Same setup",
                        "Same setup + refine alignment",
                        "Part shifted slightly",
                        "Part repositioned upright",
                        "Flipped part (landmarks)"},0);
                    if(mode<0)break;
                    alignment.tryRefine=mode==1;alignment.alignPart=mode==2;alignment.upright=mode==3;manual=mode==4;
                }
                firstFile.clear();nextFile.clear();
                additions.clear();
                vector<wchar_t> names(65536);
                auto buf=names.data();
                OPENFILENAMEW f{sizeof(f)};f.hwndOwner=win;f.lpstrFile=buf;f.nMaxFile=DWORD(names.size());
                f.lpstrFilter=id==Add?L"" SF_NAME " captures and recorded views\0*.npz;*_views.bin\0":
                    L"" SF_NAME " scans, meshes and recorded views\0*.npz;*.ply;*_views.bin\0Captures\0*.npz\0Re-track recorded views\0*_views.bin\0Clouds and meshes\0*.ply\0";
                f.lpstrInitialDir=outputDir.c_str();f.Flags=OFN_FILEMUSTEXIST|OFN_NOCHANGEDIR;
                if(id==Add&&!manual){
                    f.Flags|=OFN_EXPLORER|OFN_ALLOWMULTISELECT;
                    f.lpstrTitle=L"Combine scans - select one or more recordings";
                }
                if(!GetOpenFileNameW(&f)){
                    if(CommDlgExtendedError()==FNERR_BUFFERTOOSMALL)throw runtime_error("Select fewer files at a time.");
                    break;
                }
                fs::path path(buf);
                if(id==Add&&!manual&&f.nFileOffset>wcslen(buf)){
                    for(auto file=buf+wcslen(buf)+1;*file;file+=wcslen(file)+1)
                        additions.push_back(path/file);
                    if(!additions.empty())path=additions.front();
                }
                if(manual){
                    f.lpstrFilter=L"Ordered XYZ landmarks\0*.xyz\0";
                    f.lpstrTitle=L"1. Pick list for the currently loaded base capture";buf[0]=0;
                    if(!GetOpenFileNameW(&f))break;
                    firstFile=buf;
                    f.lpstrTitle=L"2. Matching pick list for the additional capture";buf[0]=0;
                    if(!GetOpenFileNameW(&f))break;
                    nextFile=buf;
                    if(firstFile==nextFile){note="Choose two separate landmark lists.";break;}
                }
                if(legacyDiscs&&path.extension()!=L".npz")throw runtime_error("Shift + Open needs an older turntable NPZ.");
                if(id==Load&&!discardOK())break;
                start(id==Add?Adding:Loading,path,legacyDiscs);
                break;}
            }
        }
        buttons();
        for(int n:{ScanTab,ReviewTab,Options,ShowPoints,ShowMesh,Heat})InvalidateRect(item(n),nullptr,FALSE);
        InvalidateRect(win,nullptr,FALSE);
    }
    bool launchTest=false;
    desktop::Reply receive(const desktop::Request& request){
        using desktop::Action;
        using desktop::Reply;
        if(request.action==Action::Focus)return Reply::Accepted;
        if(job!=Idle||closing||dragButton||!IsWindowEnabled(win))return Reply::Busy;
        if(request.action==Action::Calibrate&&wizard==Prepare)return Reply::Accepted;
        if(wizard!=Off)return Reply::Busy;
        if(pendingWork()){
            note="Kept your work open. Save it before switching files or calibrating.";
            InvalidateRect(win,nullptr,FALSE);
            return Reply::Unsaved;
        }
        if(request.action==Action::Calibrate)act(Calibrate);
        else{
            error_code ec;
            if(!fs::is_regular_file(request.file,ec))return Reply::Invalid;
            previewOnLoad=request.action==Action::Preview;
            start(Loading,request.file);
        }
        return Reply::Accepted;
    }
    static LRESULT CALLBACK proc(HWND hwnd,UINT msg,WPARAM wp,LPARAM lp){
        auto p=(Studio*)GetWindowLongPtr(hwnd,GWLP_USERDATA);
        if(msg==WM_NCCREATE){
            p=(Studio*)((CREATESTRUCTW*)lp)->lpCreateParams;
            SetWindowLongPtr(hwnd,GWLP_USERDATA,(LONG_PTR)p);p->win=hwnd;
        }
        if(!p)return DefWindowProcW(hwnd,msg,wp,lp);
        auto &s=*p;
        int x=GET_X_LPARAM(lp),y=GET_Y_LPARAM(lp);
        switch(msg){
        case WM_CREATE:s.init();return 0;
        case WM_COPYDATA:{
            if(s.offlineTest&&!s.launchTest)return 0;
            try{
                auto request=desktop::Request::read(reinterpret_cast<const COPYDATASTRUCT*>(lp));
                if(request)return LRESULT(s.receive(*request));
            }catch(const exception&){}
            return 0;
        }
        case WM_SIZE:if(wp!=SIZE_MINIMIZED){s.lasso.clear();s.layout();}return 0;
        case WM_DISPLAYCHANGE:
            s.presenter.clear();s.presenter.error=S_OK;s.backBuffer.clear();s.layout();return 0;
        case WM_GETMINMAXINFO:((MINMAXINFO*)lp)->ptMinTrackSize={LONG(930*s.baseDpi),LONG(708*s.baseDpi)};return 0;
        case WM_ERASEBKGND:return 1;
        case WM_DRAWITEM:s.button((DRAWITEMSTRUCT*)lp);return TRUE;
        case WM_PAINT:{PAINTSTRUCT ps;auto dc=BeginPaint(hwnd,&ps);s.paint(dc);EndPaint(hwnd,&ps);return 0;}
        case WM_TIMER:if(wp==1)s.tick();else if(wp==3)s.movePuck();else if(s.job==Idle)s.watch();return 0;
        case WM_ACTIVATE:
            if(LOWORD(wp)==WA_INACTIVE){s.cancelMouse();s.stopMotion();}
            else if(s.job==Idle&&s.item(Build)){s.checkSpace();s.buttons();InvalidateRect(hwnd,nullptr,FALSE);}
            break;
        case WM_INPUT_DEVICE_CHANGE:
            s.stopMotion();s.puck.detect();InvalidateRect(hwnd,nullptr,FALSE);return 0;
        case WM_INPUT:
            if(GET_RAWINPUT_CODE_WPARAM(wp)==RIM_INPUT&&s.hasView()&&!s.lasso.active){
                int delta=0;
                bool motion=s.puck.read((HRAWINPUT)lp,!s.dragButton,delta);
                if(delta&&s.canNavigate()){
                    DWORD pos=GetMessagePos();
                    POINT pt{GET_X_LPARAM(pos),GET_Y_LPARAM(pos)};
                    if(GetAncestor(WindowFromPoint(pt),GA_ROOT)==hwnd)s.wheelZoom(delta,pt);
                }
                if(motion&&s.canNavigate()){
                    if(s.puck.fit){s.fitView();s.puck.held=true;}
                    else if(!s.navigating){
                        s.beginOrbit();s.navigating=SetTimer(hwnd,3,16,nullptr)!=0;
                    }
                }
            }
            break; // DefWindowProc releases foreground input resources.
        case WM_COMMAND:
            if(HIWORD(wp)==BN_CLICKED)try{s.act(LOWORD(wp));}catch(exception& e){s.note=e.what();InvalidateRect(hwnd,nullptr,FALSE);}
            return 0;
        case WM_LBUTTONDOWN:case WM_RBUTTONDOWN:case WM_MBUTTONDOWN:
            s.mouseDown(msg,x,y);return 0;
        case WM_CANCELMODE:case WM_CAPTURECHANGED:s.cancelMouse();break;
        case WM_LBUTTONUP:case WM_MBUTTONUP:case WM_RBUTTONUP:
            s.mouseUp(msg==WM_LBUTTONUP?WM_LBUTTONDOWN:msg==WM_RBUTTONUP?WM_RBUTTONDOWN:WM_MBUTTONDOWN,
                      x,y,(wp&MK_SHIFT)!=0);return 0;
        case WM_MOUSEMOVE:s.mouseMove(x,y);return 0;
        case WM_MOUSEWHEEL:{
            if(s.lasso.drawing||s.lasso.selected())return 0;
            INPUT_MESSAGE_SOURCE source{};
            GetCurrentInputMessageSource(&source);
            if(!s.canNavigate()||s.puck.wheel.legacy(s.puck.nativeAxes(),source.deviceType))
                s.wheelZoom(GET_WHEEL_DELTA_WPARAM(wp),{x,y});
            return 0;
        }
        case WM_CLOSE:
            if((s.unsaved||!s.lasso.history.empty())&&s.job!=Saving&&s.job!=Camera&&!s.discardOK())return 0;
            if(s.job==Watching){DestroyWindow(hwnd);return 0;}
            if(s.job!=Idle){s.closing=!(s.unsaved&&s.job==Camera);s.live->stop=true;return 0;}
            DestroyWindow(hwnd);return 0;
        case WM_DESTROY:s.presenter.clear();PostQuitMessage(0);return 0;
        }
        return DefWindowProcW(hwnd,msg,wp,lp);
    }
    void renderLayout(){
        // Paint our own inactive child controls to a private DIB. No
        // screen access, window focus or input events are involved.
        GuideBitmap target(w,h);
        paint(target.dc);
        vector<RECT> visible;
        for(int id=Preset;id<=Last;id++){
            HWND control=item(id);
            if(!(GetWindowLongPtr(control,GWL_STYLE)&WS_VISIBLE))continue;
            DRAWITEMSTRUCT d{};d.CtlID=id;d.hwndItem=control;d.hDC=target.dc;
            d.itemState=IsWindowEnabled(control)?0:ODS_DISABLED;
            RECT pos;GetWindowRect(control,&pos);GetClientRect(control,&d.rcItem);
            POINT point{pos.left,pos.top};ScreenToClient(win,&point);
            RECT bounds{point.x,point.y,point.x+d.rcItem.right,point.y+d.rcItem.bottom},overlap;
            if(IsRectEmpty(&bounds)||bounds.left<0||bounds.top<0||bounds.right>w||bounds.bottom>h)
                throw runtime_error("Button outside client area: "+to_string(id));
            if(!setupPage&&IntersectRect(&overlap,&viewport,&bounds))
                throw runtime_error("Button covers 3D view: "+to_string(id));
            for(auto other:visible)if(IntersectRect(&overlap,&other,&bounds))
                throw runtime_error("Overlapping buttons: "+to_string(id));
            visible.push_back(bounds);
            int saved=SaveDC(target.dc);
            SetViewportOrgEx(target.dc,point.x,point.y,nullptr);button(&d);
            RestoreDC(target.dc,saved);
        }
        GdiFlush();layoutBitmap=target.bitmap();
    }
    // Regression test on an off-screen window. Exercise the same project()
    // path as a real orbit, including the full-resolution frame on release.
    double pickError()const{
        // A round trip through projection alone cannot detect a bad GPU
        // depth map. Check a visible pixel against the actual PLY faces.
        int w=zbuffer.cols,h=zbuffer.rows;
        V pixel;double best=1.e20;
        for(int y=0;y<h;y++){
            auto row=zbuffer.ptr<float>(y);
            for(int x=0;x<w;x++){
                if(row[x]>=1.e6f)continue;
                double dx=x+.5-w*.5,dy=y+.5-h*.5,r=dx*dx+dy*dy;
                if(r<best){best=r;pixel=V(x+.5,y+.5,row[x]);}
            }
        }
        if(best==1.e20)throw runtime_error("Empty pick buffer");
        V p=camera.unproject(pixel,w,h);
        double error=1.e9;
        for(auto f:faces){
            V a=V(solid[f[0]])-p,b=V(solid[f[1]])-p,c=V(solid[f[2]])-p;
            bool nearPoint=true;
            for(int k=0;k<3;k++)if(min({a[k],b[k],c[k]})>.01||max({a[k],b[k],c[k]})<-.01){
                nearPoint=false;break;
            }
            if(!nearPoint)continue;
            V n=(b-a).cross(c-a);
            if(n.dot(n)<1e-20)continue;
            n=cv::normalize(n);
            if(min({a.cross(b).dot(n),b.cross(c).dot(n),c.cross(a).dot(n)})<-.0005)continue;
            error=min(error,abs(n.dot(a)));
        }
        if(error>.005)throw runtime_error("Pick did not land on a measured triangle");
        return error;
    }
    void checkMouse();
    string checkPresentation(bool fallback);
    string checkReview(int alternative);
    string checkEdits();
    string orbitCheck(bool build){
        if(view.empty())throw runtime_error("No scan or mesh to inspect");
        setupPage=false;layout();
        int minimum=INT_MAX,maximum=0,n=0,triangles=0,hardware=0,profiles=0,presets=0;
        double total=0,steady=0,pick=0;
        const int layers=saved.samples?(build?3:2):1;
        for(int pass=0;pass<layers;pass++){
            if(pass==1){
                act(ShowPoints);while(!live->done)Sleep(5);tick();
                if(!fused)throw runtime_error("Points were not loaded");
            }else if(pass==2){
                act(ShowMesh);while(!live->done)Sleep(5);tick();
                if(faces.empty())throw runtime_error("No triangle preview. "+note);
                fitSaved();
                camera.pan(.12,-.07);camera.magnify(1.3);
                const auto position=camera;
                for(int id:{Heat,ShowPoints,ShowMesh,Heat,ShowMesh}){
                    act(id);
                    if(job==Sampling){while(!live->done)Sleep(5);tick();}
                    project();
                    if((id==Heat&&!heat)||(id==ShowMesh&&!triangleFrame)||(id==ShowPoints&&!fused)||
                       !visibleSamples()||length(position.pivot-camera.pivot)>1.e-5||
                       camera.zoom!=position.zoom||camera.panX!=position.panX||camera.panY!=position.panY)
                        throw runtime_error("Layer change lost the review camera");
                }
            }
            fitSaved();project();
            if(!visibleSamples())throw runtime_error("Opening angle lost the part");
            checkMouse();
            const auto opening=camera;
            if(triangleFrame&&!edgeProfile){
                pick=max(pick,pickError());
                cv::Mat ordinary=scene.clone(),before=zbuffer.clone();
                toggleLight();project();
                if(!reliefOn||relief.value.size()!=solid.size()||cv::norm(before,zbuffer,cv::NORM_INF)!=0||
                   cv::norm(ordinary,scene,cv::NORM_INF)==0)
                    throw runtime_error("Relief must change the shading alone");
                pick=max(pick,pickError());
                toggleLight();project();
                if(reliefOn||cv::norm(ordinary,scene,cv::NORM_INF)!=0)
                    throw runtime_error("Cannot restore ordinary shading");
            }
            for(int i=0;i<=16;i++){
                camera.R=rotation(cv::normalize(V(.25,1,.125)),i*CV_PI/8.);
                navigating=i<16;scene.release();
                double start=nowSec();project();double elapsed=nowSec()-start;total+=elapsed;
                if(i>0&&i<16)steady+=elapsed;
                if(!faces.empty()){
                    if(!navigating&&!edgeProfile&&(zbuffer.empty()||!cv::countNonZero(zbuffer<1e6)))
                        throw runtime_error("No pickable mesh depth after orbit");
                    if(!triangleFrame)throw runtime_error("Moving mesh lost triangles");
                    if(!navigating&&!edgeProfile)pick=max(pick,pickError());
                    triangles++;hardware+=hardwareFrame;
                }
                int pixels=0;
                for(int y=0;y<scene.rows;y+=2){
                    auto row=scene.ptr<cv::Vec4b>(y);
                    for(int x=0;x<scene.cols;x+=2)if(row[x][0]!=32)pixels++;
                }
                if(!pixels)throw runtime_error("Review went blank during orbit");
                minimum=min(minimum,pixels);maximum=max(maximum,pixels);n++;
            }
            // Even a large pan or a wheel spin over empty space must leave
            // something visible at rest, with a usable depth buffer.
            camera.pan(5,-5);scene.release();project();
            if(!visibleSamples())throw runtime_error("Pan lost the part");
            camera.zoomAt(15,2,4,scene.cols,scene.rows);scene.release();project();
            if(!visibleSamples())throw runtime_error("Wheel lost the part");
            camera.pan(.24,0);scene.release();project();beginOrbit();
            camera.orbit(V(.19,.35,.03));scene.release();project();
            if(!visibleSamples())throw runtime_error("Orbit lost the detail");
            fitSaved();project();
            if(!visibleSamples()||camera.panX||camera.panY)throw runtime_error("Fit failed");
            for(int id=0;id<8;id++){
                presetView(id);
                if(abs(cv::determinant(camera.R)-1)>1.e-6||
                   cv::norm(camera.R*camera.R.t()-M::eye())>1.e-6)throw runtime_error("Invalid standard view");
                project();
                if(!visibleSamples())throw runtime_error("Blank standard view "+to_string(id+1));
                if(edgeProfile&&cv::countNonZero(zbuffer<1e6))
                    throw runtime_error("Outline has a pickable depth");
                profiles+=edgeProfile;presets++;
            }
            fitSaved();project();
            if(!visibleSamples()||cv::norm(camera.R-opening.R)>1.e-6||
               cv::norm(camera.pivot-opening.pivot)>1.e-5||camera.zoom!=opening.zoom)
                throw runtime_error("Fit changed the opening angle");
        }
        return "{\"ok\":true,\"camera_started\":false,\"frames\":"+to_string(n)+
            ",\"width\":"+to_string(scene.cols)+",\"height\":"+to_string(scene.rows)+",\"navigation_checked\":true"+
            ",\"mouse_checked\":true,\"mesh_frames\":"+to_string(triangles)+",\"min_visible\":"+to_string(minimum)+
            ",\"standard_views\":"+to_string(presets)+",\"edge_profiles\":"+to_string(profiles)+
            ",\"hardware_frames\":"+to_string(hardware)+",\"motion_ms\":"+to_string(steady*1000/(layers*15))+
            ",\"switched_layers\":"+(layers==3?"true":"false")+
            ",\"pick_error_mm\":"+to_string(pick)+",\"triangles\":"+to_string(faces.size())+
            ",\"hardware_error\":"+(renderer.error.empty()?"false":"true")+
            ",\"max_visible\":"+to_string(maximum)+",\"project_ms\":"+to_string(total*1000/n)+"}";
    }
    string orbitResult;
    string checkLaunch(const wstring& windowClass);
    int run(HINSTANCE instance,bool test,const desktop::Request& request={}){
        offlineTest=test;
        SetProcessDPIAware();
        launchTest=test&&__argc==3&&string(__argv[1])=="test-launch";
        wstring name=test?L"Scan.Offline."+to_wstring(GetCurrentProcessId()):desktop::windowClass;
        desktop::Startup startup;
        if(!test||launchTest){
            if(auto existing=startup.acquire(name)){
                DWORD pid=0;
                GetWindowThreadProcessId(existing,&pid);
                wchar_t caption[160]{};
                GetWindowTextW(existing,caption,int(size(caption)));
                if(!test)desktop::focus(existing);
                auto status=wstring(caption)==desktop::title?desktop::deliver(existing,request):desktop::Reply::OtherBuild;
                emit(desktop::acknowledgement(status,pid,true));
                if(status==desktop::Reply::Accepted)return 0;
                if(!test&&GetFileType(GetStdHandle(STD_OUTPUT_HANDLE))!=FILE_TYPE_PIPE)
                    MessageBoxA(nullptr,desktop::explanation(status),SF_NAME,MB_OK|MB_ICONINFORMATION);
                return 1;
            }
        }
        baseDpi=dpi=min({GetDpiForSystem()/96.f,GetSystemMetrics(SM_CYSCREEN)/770.f,GetSystemMetrics(SM_CXSCREEN)/1120.f});
        WNDCLASSW wc{};wc.hInstance=instance;wc.lpfnWndProc=proc;wc.lpszClassName=name.c_str();
        wc.hCursor=LoadCursor(nullptr,IDC_ARROW);wc.hIcon=LoadIconW(instance,MAKEINTRESOURCEW(1));
        RegisterClassW(&wc);
        HWND hWnd=CreateWindowExW(0,wc.lpszClassName,desktop::title,
            WS_OVERLAPPEDWINDOW|WS_CLIPCHILDREN,CW_USEDEFAULT,CW_USEDEFAULT,u(1090),u(748),
            nullptr,nullptr,instance,this);
        if(!hWnd)throw runtime_error("Window creation failed");
        if(launchTest){
            startup.release();
            orbitResult=checkLaunch(name);
            DestroyWindow(win);return 0;
        }
        if(test&&__argc>=3&&string(__argv[1])=="test-edit"){
            start(Loading,__argv[2]);while(!live->done)Sleep(5);tick();
            if(!saved.samples)throw runtime_error("Expected a frame archive. "+note);
            orbitResult=checkEdits();DestroyWindow(win);return 0;
        }
        if(test&&__argc>=3&&string(__argv[1])=="test-review"){
            start(Loading,__argv[2]);while(!live->done)Sleep(5);tick();
            if(!saved.samples)throw runtime_error("Expected a frame archive. "+note);
            orbitResult=checkReview(__argc>=4?objectIndex(__argv[3]):saved.object==2?0:2);
            DestroyWindow(win);return 0;
        }
        if(test&&__argc>=3&&string(__argv[1])=="test-present"){
            testPresent=true;
            start(Loading,__argv[2]);while(!live->done)Sleep(5);tick();
            if(view.empty())throw runtime_error("Missing viewer fixture. "+note);
            orbitResult=checkPresentation(__argc>=4&&string(__argv[3])=="--fallback");
            DestroyWindow(win);return 0;
        }
        if(test&&__argc>=3&&string(__argv[1])=="test-orbit"){
            bool build=false;
            for(int i=3;i<__argc;i++){
                if(string(__argv[i])=="--software")renderer.unavailable=true;
                else if(string(__argv[i])=="--mesh")build=true;
                else throw runtime_error("Unknown review test option");
            }
            SetWindowPos(win,nullptr,0,0,3840,2114,SWP_NOMOVE|SWP_NOZORDER|SWP_NOACTIVATE);
            start(Loading,__argv[2]);while(!live->done)Sleep(5);tick();
            orbitResult=orbitCheck(build);DestroyWindow(win);return 0;
        }
        if(test&&__argc>=2&&string(__argv[1])=="test-layout"){
            if(__argc>=3&&string(__argv[__argc-1])=="--4k")
                SetWindowPos(win,nullptr,0,0,3840,2114,SWP_NOMOVE|SWP_NOZORDER|SWP_NOACTIVATE);
            if(__argc>=3&&string(__argv[__argc-1])=="--compact")
                SetWindowPos(win,nullptr,0,0,u(930),u(708),SWP_NOMOVE|SWP_NOZORDER|SWP_NOACTIVATE);
            if(__argc>=3&&string(__argv[2])!="--4k"&&string(__argv[2])!="--compact"){
                start(Loading,__argv[2]);while(!live->done)Sleep(5);tick();
                if(view.empty())throw runtime_error("Missing test capture");
                if(__argc>=4&&string(__argv[3])=="points"){
                    act(ShowPoints);while(!live->done)Sleep(5);tick();
                    if(!fused)throw runtime_error("Point spacing unavailable");
                }else if(__argc>=4&&string(__argv[3])=="mesh"){
                    if(!saved.samples)throw runtime_error("Expected a frame archive");
                    act(ShowMesh);while(!live->done)Sleep(5);tick();
                    if(faces.empty())throw runtime_error("No preview. "+note);
                }
                if(__argc>=5&&string(__argv[4])=="advanced")act(Options);
                if(__argc>=5&&string(__argv[4])=="lasso")act(Lasso);
                if(__argc>=5&&string(__argv[4])=="reopen"){
                    if(!pageButton(OpenBase))throw runtime_error("No matching recording");
                    act(OpenBase);while(!live->done)Sleep(5);tick();
                    if(!saved.samples||!heat)throw runtime_error("Failed to open the base scan");
                }
                if(__argc>=5&&(string(__argv[4])=="changed"||string(__argv[4])=="compare")){
                    stage(MeshRecipe(draft.object==1?0:1));buttons();
                    if(string(__argv[4])=="compare"){
                        act(ShowMesh);
                        if(job!=Idle){while(!live->done)Sleep(5);tick();}
                        if(!other.available())throw runtime_error("Missing comparison. "+note);
                    }
                }
                if(__argc>=5&&string(__argv[4])=="iso")presetView(1);
                if(__argc>=5&&string(__argv[4])=="relief")toggleLight();
            }
            renderLayout();DestroyWindow(win);return 0;
        }
        if(test){
            SpaceMouse::test();
            // Exercise both sides of the manual storage boundary regardless
            // of how much disk space the machine running the test has.
            for(uint64_t free:{captureBudget-1,captureBudget,freeReserve-1}){
                updateSpace(free);buttons();
                char text[64];GetWindowTextA(item(Preview),text,64);
                if(previewOnly||storageGap!=(free<captureBudget?1:0)||
                   string(text)!=(free<captureBudget?"Preview   /   RAM only":"Start preview"))
                    throw runtime_error("Desktop storage mode");
            }
            checkSpace();buttons();
            // Exercise the actual window controls, both active layouts,
            // and recovery to the idle viewer without a camera handle.
            for(auto kind:{Camera,Watching}){
                job=kind;live->temporary=true;live->record=true;
                auto sample=make_shared<guide::View>();
                sample->stats.frames=4;sample->stats.phase=guide::Stats::Scanning;
                sample->stats.tick=GetTickCount64();sample->stats.seen=1;sample->stats.blue=1;
                sample->append({1,2,290},{255,151,45,255},false);
                live->monitor=sample;
                live->preview=cv::Mat::zeros(512,640,CV_8UC4);
                buttons();
                auto dc=GetDC(win);paint(dc);ReleaseDC(win,dc);
                if(!scanLayout||!hasView()||dashboard.scene.empty()||
                    !(GetWindowLongPtr(item(Reset),GWL_STYLE)&WS_VISIBLE)||
                    (GetWindowLongPtr(item(Build),GWL_STYLE)&WS_VISIBLE)||
                    !IsWindowEnabled(item(Stop))||!IsWindowEnabled(item(Record)))
                    throw runtime_error("Live dashboard layout");
                checkMouse();
                auto &nav=navigation();nav.orbit(V(.1,.1,0));nav.magnify(2.);
                if(!dashboard.manual||camera.zoom!=1)throw runtime_error("Separate 3D navigation");
                act(Reset);
                if(dashboard.manual||nav.zoom!=1.)throw runtime_error("Live view reset");
                if(kind==Camera){
                    act(Record);if(live->record)throw runtime_error("Live pause");
                    act(Record);if(!live->record)throw runtime_error("Live resume");
                    act(Stop);if(!live->stop)throw runtime_error("Stop");
                }
                job=Idle;live=make_unique<Live>();buttons();
                if(scanLayout||!(GetWindowLongPtr(item(Preview),GWL_STYLE)&WS_VISIBLE))
                    throw runtime_error("Restore after live view");
            }
            Coverage underside;underside.usePlate({0,0,-1},{0,0,300});
            Frame sample{Pose{},Cloud{{0,0,300}},.1};
            underside.add(sample);
            if(!underside.cells.empty())throw runtime_error("Plate included in coverage");
            sample.flipped=true;sample.alignmentRms=.4;
            for(int i=0;i<5;i++){
                sample.pose.t[0]=15*i;sample.xyz.front()[0]=float(-15*i);
                underside.add(sample);
            }
            if(underside.cells.size()!=1||underside.blue)throw runtime_error("Underside confidence");
            auto previousSettings=draft;
            draft.repeat="passes";
            if(draft==previousSettings)throw runtime_error("Repeat ignored by mesh cache");
            draft=previousSettings;draft.detail=!draft.detail;
            if(draft==previousSettings)throw runtime_error("Detail ignored by mesh cache");
            draft=previousSettings;draft.onePiece=!draft.onePiece;
            if(draft==previousSettings)throw runtime_error("Component choice ignored by mesh cache");
            draft=previousSettings;draft.refineFrames=!draft.refineFrames;
            if(draft==previousSettings)throw runtime_error("Alignment ignored by mesh cache");
            draft=previousSettings;
            if(__argc>2){
                start(Loading,__argv[2]);while(!live->done)Sleep(10);tick();
                if(view.empty())throw runtime_error("Viewer could not load scan");
            }
            auto dc=GetDC(win);paint(dc);ReleaseDC(win,dc);
            if(!item(Build)||w<1||(__argc>2&&scene.empty()))throw runtime_error("Window self-test failed");
            if(!view.empty()){
                checkMouse();
                camera.panX=.1;camera.panY=-.08;camera.orbit(V(.08,.02,.16));
                navigating=true;scene.release();project();stopMotion();project();
                if(scene.empty()||(!faces.empty()&&zbuffer.empty()))throw runtime_error("3D redraw failed");
                fitView();
            }
            if(saved.samples){
                unsaved=true;buttons();
                char text[64];GetWindowTextA(item(Add),text,64);
                if(string(text)!="Save scan"||!IsWindowEnabled(item(Add)))throw runtime_error("Save RAM capture");
                unsaved=false;buttons();
                act(BlockCheck);
                while(!live->done)Sleep(10);
                tick();
                if(wizard!=BlockReview||job!=Idle||!IsWindowEnabled(item(Stop)))
                    throw runtime_error("Block check failed. "+note);
                dc=GetDC(win);paint(dc);ReleaseDC(win,dc);
                act(Stop);
                if(wizard!=Off||view.empty())throw runtime_error("Block review did not restore the view");
            }
            act(Calibrate);
            if(wizard!=Prepare||!(GetWindowLongPtr(item(Preview),GWL_STYLE)&WS_VISIBLE))
                throw runtime_error("Calibration home failed");
            dc=GetDC(win);paint(dc);ReleaseDC(win,dc);
            act(Stop);
            if(wizard!=Off||job!=Idle)throw runtime_error("Calibration cancel failed");
            wizard=Review;live->routine.offer=true;buttons();
            dc=GetDC(win);paint(dc);ReleaseDC(win,dc);
            act(Stop);
            DestroyWindow(win);return 0;
        }
        auto status=receive(request);
        if(status!=desktop::Reply::Accepted)throw runtime_error(desktop::explanation(status));
        ShowWindow(win,GetSystemMetrics(SM_CXSCREEN)>=3200?SW_SHOWMAXIMIZED:SW_SHOW);UpdateWindow(win);
        startup.release();
        emit(desktop::acknowledgement(status,GetCurrentProcessId(),false));
        MSG msg;
        while(GetMessageW(&msg,nullptr,0,0)>0){
            if(msg.message==WM_KEYDOWN&&canCut()){
                int key=int(msg.wParam);
                if(key==VK_ESCAPE&&lasso.active){act(Lasso);continue;}
                if(key==VK_DELETE&&lasso.selected()){SendMessageW(win,WM_COMMAND,RemoveSelected,0);continue;}
                if(key=='Z'&&(GetKeyState(VK_CONTROL)&0x8000)){
                    if(!(msg.lParam&(1LL<<30)))SendMessageW(win,WM_COMMAND,UndoCut,0);
                    continue;
                }
                if(lasso.drawing||lasso.selected())continue;
            }
            if(msg.message==WM_KEYDOWN&&msg.wParam=='C'&&meshVisible()&&other.available()&&
               !changed()&&!dragButton&&!(GetKeyState(VK_CONTROL)&0x8000)){
                if(!(msg.lParam&(1LL<<30)))act(showingB?SlotA:SlotB);
                continue;
            }
            if(msg.message==WM_KEYDOWN&&msg.wParam=='L'&&meshVisible()&&!(GetKeyState(VK_CONTROL)&0x8000)){
                if(!(msg.lParam&(1LL<<30)))toggleLight();
                continue;
            }
            if(msg.message==WM_KEYDOWN&&msg.wParam>='1'&&msg.wParam<='8'&&hasView()&&!inScan()&&!(GetKeyState(VK_CONTROL)&0x8000)){
                if(!(msg.lParam&(1LL<<30)))presetView(int(msg.wParam-'1'));
                continue;
            }
            if(msg.message==WM_KEYDOWN&&msg.wParam=='F'&&hasView()&&!(GetKeyState(VK_CONTROL)&0x8000)){
                if(!(msg.lParam&(1LL<<30)))fitView();
                continue;
            }
            if(msg.message==WM_KEYDOWN&&(msg.wParam==VK_F11||(fullscreen&&msg.wParam==VK_ESCAPE))){
                if(!(msg.lParam&(1LL<<30)))toggleFull();
                continue;
            }
            if(!IsDialogMessageW(win,&msg)){TranslateMessage(&msg);DispatchMessageW(&msg);}
        }
        return 0;
    }
};
