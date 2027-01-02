// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include <CL/cl.h>
#include "store.hpp"
#include "surfels.hpp"
#include "frame_fit.hpp"
#include "depth_fit.hpp"
#include "mesh_evidence.hpp"
#include "mesh_cleanup.hpp"
#include "surface_nets.hpp"
#include "volume_grid.hpp"
struct CL {
    HMODULE lib=LoadLibraryExW(L"OpenCL.dll",nullptr,LOAD_LIBRARY_SEARCH_SYSTEM32);
    template<class T>T get(const char* name){
        auto p=lib?GetProcAddress(lib,name):nullptr;
        if(!p)throw runtime_error("OpenCL driver unavailable");
        return reinterpret_cast<T>(p);
    }
#define BIND(sym) decltype(&::cl##sym) sym=get<decltype(&::cl##sym)>("cl" #sym)
    BIND(GetPlatformIDs);BIND(GetDeviceIDs);BIND(GetDeviceInfo);
    BIND(CreateContext);BIND(CreateCommandQueue);BIND(CreateProgramWithSource);BIND(BuildProgram);
    BIND(CreateBuffer);BIND(CreateKernel);BIND(SetKernelArg);BIND(EnqueueFillBuffer);
    BIND(EnqueueNDRangeKernel);BIND(EnqueueReadBuffer);
    BIND(ReleaseMemObject);BIND(ReleaseCommandQueue);BIND(ReleaseProgram);BIND(ReleaseKernel);BIND(ReleaseContext);
#undef BIND
    cl_context ctx=nullptr;
    cl_command_queue queue=nullptr;
    cl_program program=nullptr;
    vector<cl_mem> allocation;
    vector<cl_kernel> kernels;
    string gpu;
    static void ok(int v){if(v)throw runtime_error("OpenCL failure "+to_string(v));}
    void init(){
        cl_platform_id platforms[16];cl_uint count=0;
        ok(GetPlatformIDs(16,platforms,&count));
        cl_device_id dev=nullptr;
        for(unsigned i=0;i<min(16u,count);i++){
            cl_device_id devices[16];cl_uint n=0;
            if(GetDeviceIDs(platforms[i],CL_DEVICE_TYPE_GPU,16,devices,&n))continue;
            for(unsigned j=0;j<min(16u,n);j++){
                char name[512]={};
                GetDeviceInfo(devices[j],CL_DEVICE_NAME,sizeof(name),name,nullptr);
                if(!dev||strstr(name,"B580")){dev=devices[j];gpu=name;}
            }
        }
        if(!dev)throw runtime_error("No OpenCL GPU");
        cl_int e;
        ctx=CreateContext(nullptr,1,&dev,nullptr,nullptr,&e);ok(e);
        queue=CreateCommandQueue(ctx,dev,0,&e);ok(e);
        ifstream file(appDir/"surface.cl");
        string src((istreambuf_iterator<char>(file)),{});
        const char* ptr=src.c_str();
        program=CreateProgramWithSource(ctx,1,&ptr,nullptr,&e);ok(e);
        ok(BuildProgram(program,1,&dev,"-cl-std=CL1.2 -DINSPIRE_PLATE_GRID=1 -DSF_PACKED_VOLUME=1",nullptr,nullptr));
    }
    cl_mem buffer(size_t size,void* host=nullptr){
        cl_int e;
        auto b=CreateBuffer(ctx,host?CL_MEM_READ_ONLY|CL_MEM_COPY_HOST_PTR:CL_MEM_READ_WRITE,size,host,&e);
        ok(e);allocation.push_back(b);return b;
    }
    template<class... T>void run(const char* name,size_t size,const T&... args){
        cl_int e;auto k=CreateKernel(program,name,&e);ok(e);kernels.push_back(k);
        int i=0;
        (ok(SetKernelArg(k,i++,sizeof(T),&args)),...);
        ok(EnqueueNDRangeKernel(queue,k,1,nullptr,&size,nullptr,0,nullptr,nullptr));
    }
    ~CL(){
        for(auto k:kernels)ReleaseKernel(k);
        for(auto b:allocation)ReleaseMemObject(b);
        if(program)ReleaseProgram(program);
        if(queue)ReleaseCommandQueue(queue);
        if(ctx)ReleaseContext(ctx);
        FreeLibrary(lib);
    }
};
struct Mesh {
    MeshEvidence evidence;
    FrameFit frameFit;
    optical::Reconstruction depth;
    SurfaceDetail detail;
    bool autoPlate=false,removedPlate=false;
    string repeat="off";
    double confidence=0;
    int method=0;
    size_t inputSamples=0,confirmedSamples=0;
    int slabs=0,regions=0;
    // Test the registered hits before PCA, interpolation or GPU fusion. A
    // stripe can put many samples in a cell, but they share a single eye.
    void confirm(vector<cv::Vec4f>& samples,const vector<cv::Vec4f>& poses,const Capture& cap){
        inputSamples=confirmedSamples=samples.size();
        if(repeat=="off")return;
        bool passes=repeat=="passes";
        if(!passes&&repeat!="views")throw runtime_error("Repeat must be off, views or passes.");
        if(passes&&!cap.frames.back().pass)throw runtime_error("Two passes required. Use Add pass first.");
        struct Hit {uint64_t key;int index;};
        vector<Hit> hits;hits.reserve(samples.size());
        auto eye=[&](int id){return V(poses[3*id][3],poses[3*id+1][3],poses[3*id+2][3]);};
        for(int j=0;j<int(samples.size());j++){
            auto p=samples[j];int i=3*int(p[3]);p[3]=1;
            uint64_t key=0;
            for(int k=0;k<3;k++){
                int cell=int(floor(poses[i+k].dot(p)/.40));
                key=(key<<21)|uint64_t(cell+1048576);
            }
            hits.push_back({key,j});
        }
        sort(hits.begin(),hits.end(),[](const Hit& a,const Hit& b){
            return a.key==b.key?a.index<b.index:a.key<b.key;
        });
        vector<unsigned char> keep(samples.size());
        const double limit=cos(2*CV_PI/180);
        for(size_t j=0,end;j<hits.size();j=end){
            for(end=j+1;end<hits.size()&&hits[j].key==hits[end].key;end++){}
            if(end==j+1)continue;
            int first=int(samples[hits[j].index][3]),last=first;
            uint64_t key=hits[j].key;V center;
            for(int i=2;i>=0;i--,key>>=21)center[i]=(int(key&2097151)-1048576+.5)*.40;
            V ray=cv::normalize(eye(first)-center);
            for(size_t k=j+1;k<end;k++){
                int id=int(samples[hits[k].index][3]);
                if(id==last)continue;
                last=id;
                if(passes ? cap.frames[id].pass!=cap.frames[first].pass :
                   ray.dot(cv::normalize(eye(id)-center))<=limit){
                    for(size_t l=j;l<end;l++)keep[hits[l].index]=1;
                    break;
                }
            }
        }
        size_t n=0;
        for(size_t j=0;j<samples.size();j++)if(keep[j])samples[n++]=samples[j];
        samples.resize(n);confirmedSamples=n;
        if(!n)throw runtime_error("No repeated surface cells. Add another view or pass.");
    }
    bool small=false;
    bool surfels=false;
    bool part=false,mainOnly=false;
    int discarded=0,removedIslands=0,shortEdges=0,separatedFans=0;
    int components=0,largestPct=0,detachedTriangles=0,removedTags=0,tagSamples=0;
    int boundary=0,nonmanifold=0;
    void countPieces(const Points* tags=nullptr,V center={},V normal={}){
        vector<int> parent(points.size()),sizes(points.size(),0);
        iota(parent.begin(),parent.end(),0);
        auto root=[&](int a){
            while(parent[a]!=a){parent[a]=parent[parent[a]];a=parent[a];}
            return a;
        };
        for(auto tri:faces){
            int a=root(tri[0]);
            for(int j=1;j<3;j++){
                int b=root(tri[j]);
                if(a==b)continue;
                if(sizes[b]>sizes[a])swap(a,b);
                parent[b]=a;sizes[a]+=sizes[b];sizes[b]=0;
            }
            sizes[a]++;
        }
        int keep=int(max_element(sizes.begin(),sizes.end())-sizes.begin());
        if(mainOnly)detachedTriangles+=int(faces.size())-sizes[keep];
        // Isolated specks have a very different scale from detached wheels,
        // rim fragments and separate parts. Never keep just the largest
        // component unless the operator explicitly requests that.
        if(evidence.applied&&!mainOnly){
            vector<double> area(points.size());
            for(auto f:faces){
                int i=root(f[0]);if(i==keep||area[i]>.6)continue;
                P a=points[f[0]];
                area[i]+=.5*cv::norm((points[f[1]]-a).cross(points[f[2]]-a));
            }
            for(int i=0;i<int(sizes.size());i++)
                if(i!=keep&&sizes[i]&&area[i]<.55){sizes[i]=0;removedIslands++;}
            if(tags)removedTags+=cleanup::removeTags(points,root,keep,sizes,*tags,center,normal);
        }
        components=int(count_if(sizes.begin(),sizes.end(),[](int n){return n>0;}));
        if(mainOnly||evidence.applied){
            Cloud used;vector<int> index(points.size(),-1);
            size_t count=0;
            for(auto f:faces)if(mainOnly?root(f[0])==keep:sizes[root(f[0])]!=0){
                for(int k=0;k<3;k++){
                    int &id=index[f[k]];
                    if(id<0){id=int(used.size());used.push_back(points[f[k]]);}
                    f[k]=id;
                }
                faces[count++]=f;
            }
            discarded+=int(faces.size()-count);
            faces.resize(count);points.swap(used);
            if(mainOnly)components=1;
        }
        largestPct=int(round(100.*sizes[keep]/faces.size()));
        vector<uint64_t> edges;edges.reserve(3*faces.size());
        for(auto f:faces)for(int i=0;i<3;i++){
            int a=f[i],b=f[(i+1)%3];
            edges.push_back((uint64_t(min(a,b))<<32)|uint32_t(max(a,b)));
        }
        sort(edges.begin(),edges.end());
        vector<uint64_t> invalid;
        vector<int> openAt;
        if(mainOnly||evidence.applied)openAt.assign(points.size(),0);
        for(size_t i=0,j;i<edges.size();i=j){
            for(j=i+1;j<edges.size()&&edges[j]==edges[i];j++){}
            if(j-i==1)boundary++;
            if(j-i==1&&!openAt.empty()){openAt[edges[i]>>32]++;openAt[uint32_t(edges[i])]++;}
            if(j-i>2){nonmanifold++;invalid.push_back(edges[i]);}
        }
        // Rarely, both sides of a saddle reconnect inside neighboring
        // cubes. Leave the ambiguous spot open in evidence-based output.
        if((mainOnly||evidence.applied)&&!invalid.empty()){
            auto bad=[&](cv::Vec3i f){
                for(int k=0;k<3;k++){
                    int a=f[k],b=f[(k+1)%3];
                    if(binary_search(invalid.begin(),invalid.end(),(uint64_t(min(a,b))<<32)|uint32_t(max(a,b))))return true;
                }
                return false;
            };
            auto end=remove_if(faces.begin(),faces.end(),bad);
            discarded+=int(faces.end()-end);faces.erase(end,faces.end());
            if(faces.empty())throw runtime_error("No unambiguous surface");
            boundary=nonmanifold=0;
            countPieces();
        }else if(!openAt.empty()){
            int extra=cleanup::splitFans(points,faces,openAt);
            if(extra){
                separatedFans+=extra;
                boundary=nonmanifold=0;
                countPieces();
            }
        }
    }
    Cloud points;
    vector<cv::Vec3i> faces;
    double pitch=.2;
    string gpu;
    fs::path file;
    void build(const Capture& cap,bool cut,float support,bool save=true){
        if(!cap.samples || cap.world.size()<4)throw runtime_error("Capture a part first");
        if(autoPlate)cut=MeshEvidence::supportedPlate(cap);
        removedPlate=cut;
        V center=meanPt(cap.world),normal{};
        M grid=M::eye();
        V origin{};
        if(cut){
            M cov=M::zeros(),u,vt;V sv;
            for(V p:cap.world)cov+=(p-center)*(p-center).t();
            cv::SVD::compute(cov,sv,u,vt);
            normal={vt(2,0),vt(2,1),vt(2,2)};
            if(normal.dot(center)>0)normal=-normal;
            if(sqrt(sv[2]/cap.world.size())>1.)throw runtime_error("Markers are not coplanar. Disable plate crop.");
            // Keep the voxel grid parallel to the plate. Undo the rotation on export.
            V x=cv::normalize(V(0,1,0).cross(normal));
            if(length(x)<.99)x=cv::normalize(V(1,0,0).cross(normal));
            V y=normal.cross(x);
            grid=M(x[0],x[1],x[2],y[0],y[1],y[2],normal[0],normal[1],normal[2]);
            origin=center;
        }
        vector<cv::Vec4f> samples,poses;
        cleanup::PlateRings halos;
        if(part&&cut&&evidence.mode!=MeshEvidence::All)halos.start(cap,grid,origin);
        V lo(1e6,1e6,1e6),hi=-lo;
        for(auto& frame:cap.frames){
            Pose p{grid*frame.pose.R,grid*(frame.pose.t-origin)};
            float id=float(poses.size()/3);
            for(int i=0;i<3;i++)poses.emplace_back(float(p.R(i,0)),float(p.R(i,1)),float(p.R(i,2)),float(p.t[i]));
            for(auto a:frame.xyz){
                V x=p(V(a));
                if(cut){
                    if(!halos.tags.empty()&&x[2]<=7&&!frame.flipped)halos.observe(x,frame.pass,int(id));
                    if(x[2]<(frame.flipped?-2:1))continue;
                    if(!autoPlate&&(x[2]>(small?54:96)||hypot(x[0],x[1])>(small?45:64)))continue;
                }
                for(int j=0;j<3;j++){lo[j]=min(lo[j],x[j]);hi[j]=max(hi[j],x[j]);}
                samples.emplace_back(a[0],a[1],a[2],id);
            }
        }
        if(samples.empty())throw runtime_error("No points in the crop");
        if(part){
            cv::Mat density=cv::Mat::zeros(96,96,CV_32S),labels;
            auto position=[&](cv::Vec4f p){
                int i=3*int(p[3]);p[3]=1;
                return V(poses[i].dot(p),poses[i+1].dot(p),poses[i+2].dot(p));
            };
            auto bin=[](V x){return cv::Point(int((x[0]+70)/1.5),int((x[1]+70)/1.5));};
            for(auto p:samples)density.at<int>(bin(position(p)))++;
            int count=cv::connectedComponents(density>=12,labels);
            if(count<2)throw runtime_error("No connected footprint. Try plate crop.");
            vector<int> votes(count);
            for(auto p:samples)votes[labels.at<int>(bin(position(p)))]++;
            int best=int(max_element(votes.begin()+1,votes.end())-votes.begin());
            cv::Mat mask;cv::dilate(labels==best,mask,cv::Mat());
            halos.finish();
            lo=V::all(1e6);hi=-lo;
            size_t used=0;
            for(auto p:samples){
                V x=position(p);if(!mask.at<uchar>(bin(x)))continue;
                if(halos.reject(x,cap.frames[int(p[3])].pass)){tagSamples++;continue;}
                for(int j=0;j<3;j++){lo[j]=min(lo[j],x[j]);hi[j]=max(hi[j],x[j]);}
                samples[used++]=p;
            }
            samples.resize(used);
            if(!used)throw runtime_error("No raised part outside the markers. Try a fixed crop.");
        }
        confirm(samples,poses,cap);
        evidence.filter(samples,cap,cut,part);
        confirmedSamples=samples.size();
        if(confirmedSamples!=inputSamples){
            // Rejected background points must not consume the voxel budget
            // and silently increase the spacing over the actual part.
            lo=V::all(1e6);hi=-lo;
            for(auto h:samples){
                int i=3*int(h[3]);h[3]=1;
                for(int j=0;j<3;j++){
                    double x=poses[i+j].dot(h);
                    lo[j]=min(lo[j],x);hi[j]=max(hi[j],x);
                }
            }
        }
        if(surfels&&detail.enabled&&evidence.mode!=MeshEvidence::All)
            depth.cameras(samples,poses,cap,grid,origin,lo,hi,appDir);
        frameFit.optimize(samples,poses,cap,lo,hi,grid,origin,depth.aligned?&depth.bundle.corrections:nullptr);
        depth.depths(samples,poses,cap,true);
        if(depth.applied()){
            lo=V::all(1e6);hi=-lo;
            for(auto h:samples){
                int i=3*int(h[3]);h[3]=1;
                for(int j=0;j<3;j++){
                    double x=poses[i+j].dot(h);
                    lo[j]=min(lo[j],x);hi[j]=max(hi[j],x);
                }
            }
        }
        if(detail.enabled&&!surfels)throw runtime_error("Surface detail requires local planes.");
        auto prepare=[&](auto& hits,auto& transforms,bool bounded){
            Surfels surface;
            surface.bins.bounded=bounded;
            surface.prepare(hits,transforms,lo,hi,pitch,cap.frames,confidence,method,evidence.applied,&detail,
                            depth.aligned?depth.ranges.pivotMean:0.f);
        };
        vector<VolumeGrid> boxes;
        auto whole=VolumeGrid::whole(lo,hi,pitch,surfels,frameFit.applied);
        if(surfels&&!whole.fits()&&VolumeGrid::canPartition(lo,hi,pitch)){
            // An isolated patch should not lower the resolution of the
            // whole scan. Retain the measurements for the dense fallback.
            auto hits=samples,transforms=poses;
            try{
                prepare(hits,transforms,true);
                boxes=VolumeGrid::regions(hits,transforms,pitch);
                if(!boxes.empty()){samples.swap(hits);poses.swap(transforms);}
            }catch(const SurfaceBins::Limit&){ /* Use the bounded dense path. */ }
        }
        if(boxes.empty()){
            while(!whole.fits()){
                pitch+=.01;
                if(detail.featureMM>0&&pitch*2>detail.featureMM+1.e-8)
                    throw runtime_error("Grid too coarse for this detail. Try Main footprint, a wider detail or Auto.");
                whole=VolumeGrid::whole(lo,hi,pitch,surfels,frameFit.applied);
            }
            boxes.push_back(whole);
            if(surfels)prepare(samples,poses,false);
        }
        regions=int(boxes.size());
        {
            // Reuse one allocation across all regions and their slabs.
            auto batches=VolumeGrid::pack(boxes);
            size_t capacity=0;
            for(auto& batch:batches)capacity=max(capacity,batch.count+1);
            vector<float> volume(capacity);
            CL cl;cl.init();gpu=cl.gpu;
            auto field=cl.buffer(capacity*8),dist=cl.buffer(capacity*4);
            auto hits=cl.buffer(samples.size()*16,samples.data());
            auto transforms=cl.buffer(poses.size()*16,poses.data());
            SurfaceNets nets;
            int previous=-1,submission=1000000+int(GetTickCount64()&0x3fffff);
            for(auto& batch:batches){
                vector<cv::Vec4i> layout(2*regions,cv::Vec4i::all(0));
                for(auto& slab:batch.slabs){
                    layout[2*slab.region]=slab.size;
                    auto p=slab.first;
                    layout[2*slab.region+1]={p[0],p[1],p[2],0};
                }
                auto table=surfels?cl.buffer(layout.size()*16,layout.data()):nullptr;
                size_t n=batch.count;
                // Never decode a previous batch when the driver returns
                // stale data. The ID must survive both kernels and transfer.
                for(int attempt=0;;attempt++){
                    ++submission;
                    volume[n]=0;
                    int zero=0;
                    CL::ok(cl.EnqueueFillBuffer(cl.queue,field,&zero,4,0,(n+1)*8,0,nullptr,nullptr));
                    if(surfels)cl.run("splat_regions",samples.size(),hits,transforms,field,table,
                                      float(1./pitch),float(clamp(1.2/pitch,4.,9.)),int(n),submission);
                    else{
                        auto& slab=batch.slabs.front();auto p=slab.first;
                        cv::Vec4f base{float(p[0]),float(p[1]),float(p[2]),float(1./pitch)};
                        cl.run("integrate",samples.size(),hits,transforms,field,slab.size,base,hits,
                               cv::Vec4i{0,0,submission,int(n)});
                    }
                    cl.run("resolve",n+1,field,dist,int(support*64));
                    CL::ok(cl.EnqueueReadBuffer(cl.queue,dist,CL_TRUE,0,(n+1)*4,volume.data(),0,nullptr,nullptr));
                    if(volume[n]==float(submission))break;
                    if(attempt>=2)throw runtime_error("Incomplete GPU transfer. Try a smaller crop or restart Scan.");
                }
                for(auto& slab:batch.slabs){
                    if(slab.region!=previous){nets=SurfaceNets{};previous=slab.region;}
                    nets.extract(volume.data()+slab.size[3],slab.size,slab.first,float(pitch),points,faces);slabs++;
                }
            }
        }
        if(cut)for(auto& p:points)p=P(grid.t()*V(p)+origin);
        auto last=remove_if(faces.begin(),faces.end(),[&](cv::Vec3i f){
            V a(points[f[0]]),b(points[f[1]]),c(points[f[2]]);
            V n=(b-a).cross(c-a);return n.dot(n)==0;
        });
        discarded+=int(faces.end()-last);faces.erase(last,faces.end());
        if(evidence.applied){
            size_t raw=faces.size();
            shortEdges=cleanup::shortEdges(points,faces,pitch);
            discarded+=int(raw-faces.size());
        }
        if(faces.empty())throw runtime_error("Insufficient surface coverage. Try larger spacing.");
        countPieces(part&&cut&&cap.world.size()>=5?&cap.world:nullptr,center,normal);
        // Marker alignment is upstream of fusion and can change topology.
        // Final detail projection moves vertices only. It never adds faces.
        double projectStart=nowSec();
        detail.project(points,faces,grid,origin,depth.ranges.eligible?&depth.ranges:nullptr);
        if(depth.ranges.eligible)depth.seconds+=nowSec()-projectStart;
        depth.release();
        if(save)write(cap);
    }
    size_t exportBytes()const{return points.size()*12+faces.size()*13+5000;}
    void write(const Capture& cap,StorageUse use=StorageUse::Agent){
        ensureSpace(outputDir,exportBytes(),use);
        auto dst=outputDir/(cap.base.filename().string()+"_mesh_"+stamp().substr(15)+".ply");
        auto tmp=dst;tmp+=L".partial";
        if(fs::exists(dst)||fs::exists(tmp))throw runtime_error("Mesh name in use. Try saving again.");
        try{
            ofstream out(tmp,ios::binary);out.exceptions(ios::badbit|ios::failbit);
            out<<"ply\nformat binary_little_endian 1.0\ncomment INSPIRE 2 mm\nelement vertex "<<points.size()
               <<"\nproperty float x\nproperty float y\nproperty float z\nelement face "<<faces.size()
               <<"\nproperty list uchar int vertex_indices\nend_header\n";
            out.write((char*)points.data(),points.size()*12);
            for(auto tri:faces){out.put(3);out.write((char*)tri.val,12);}
            out.close();
            if(!MoveFileW(tmp.c_str(),dst.c_str()))throw runtime_error("Could not publish mesh. Check the export folder.");
            file=dst;
        }catch(...){error_code ec;fs::remove(tmp,ec);throw;}
    }
};
