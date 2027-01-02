// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "native.hpp"

// Bounds use integer coordinates on the original, globally anchored grid.
// An empty gap must accommodate the whole support of both kernels and the
// neighboring surface-net cubes. This lets each region run independently
// without seams, truncating a splat or deciding which object to keep.
struct VolumeGrid {
    static constexpr size_t workLimit=136000000,planeLimit=4000000,residentLimit=34000000;
    cv::Vec3i first{};
    cv::Vec4i dim{};
    size_t plane()const{return size_t(dim[0])*dim[1];}
    bool fits(size_t remaining=workLimit)const{
        return plane()<=planeLimit&&plane()*dim[2]<=remaining;
    }
    int layers()const{return min(dim[2],int(residentLimit/plane()));}
    static int padding(double step){return int(ceil(clamp(1.2/step,4.,9.)))+2;}
    static VolumeGrid whole(V lo,V hi,double step,bool surfels,bool moved){
        VolumeGrid box;
        int guard=surfels?padding(step):4;
        if(moved)guard+=int(ceil(.20/step));
        for(int a=0;a<3;a++){
            box.first[a]=int(floor(lo[a]/step))-guard;
            box.dim[a]=int(ceil(hi[a]/step))-box.first[a]+guard+1;
        }
        return box;
    }
    static bool canPartition(V lo,V hi,double step){
        // Bound the auxiliary surfel map independently of the GPU slabs.
        // Its linear indices are signed ints. The pages themselves are
        // allocated only at observed positions.
        double cell=max(.38,step*1.6),n=1;
        for(int a=0;a<3;a++)n*=16+ceil((hi[a]-lo[a])/cell);
        return n<=256000000;
    }
    static vector<VolumeGrid> regions(const vector<cv::Vec4f>& centers,vector<cv::Vec4f>& normals,double step){
        // Use the final oriented samples after registration and local
        // fitting. Match the single-precision plate grid used by OpenCL.
        vector<cv::Vec4i> coords;
        coords.reserve(centers.size());
        float scale=float(1./step);
        for(auto q:centers)
            coords.emplace_back(cvFloor(q[0]*scale),cvFloor(q[1]*scale),cvFloor(q[2]*scale),int(coords.size()));
        vector<VolumeGrid> result;
        size_t remaining=workLimit;
        const int guard=padding(step);
        auto divide=[&](auto&& self,auto begin,auto end,int depth)->bool{
            if(result.size()>=96)return false;
            auto low=*begin,high=low;
            for(auto it=begin;it!=end;++it)for(int a=0;a<3;a++){
                low[a]=min(low[a],(*it)[a]);high[a]=max(high[a],(*it)[a]);
            }
            VolumeGrid box;
            for(int a=0;a<3;a++){
                box.first[a]=low[a]-guard;
                box.dim[a]=high[a]-low[a]+2*guard+2;
            }
            // Stop subdividing small islands. Among clear cuts, prefer
            // the one that removes the largest fraction of empty volume.
            if(depth<24&&!box.fits(400000)){
                int axis=-1,split=0;
                double best=0;
                for(int a=0;a<3;a++){
                    int length=high[a]-low[a]+1;
                    if(length<=2*guard+2)continue;
                    vector<unsigned char> occupied(length);
                    for(auto it=begin;it!=end;++it)occupied[(*it)[a]-low[a]]=1;
                    int previous=0;
                    for(int k=1;k<length;k++)if(occupied[k]){
                        int gap=k-previous;
                        if(gap>=2*guard+2&&double(gap)/box.dim[a]>best){
                            axis=a;split=low[a]+k;best=double(gap)/box.dim[a];
                        }
                        previous=k;
                    }
                }
                if(axis>=0){
                    auto mid=partition(begin,end,[&](auto q){return q[axis]<split;});
                    return self(self,begin,mid,depth+1)&&self(self,mid,end,depth+1);
                }
            }
            if(!box.fits(remaining))return false;
            remaining-=box.plane()*box.dim[2];
            // The fourth normal component is free after surfel fitting.
            for(auto it=begin;it!=end;++it)normals[(*it)[3]][3]=float(result.size());
            result.push_back(box);
            return true;
        };
        if(!coords.empty()&&!divide(divide,coords.begin(),coords.end(),0))result.clear();
        return result;
    }
    struct Slab {
        int region;
        cv::Vec3i first;
        cv::Vec4i size;
    };
    struct Batch {
        vector<Slab> slabs;
        size_t count=0;
    };
    static vector<Batch> pack(const vector<VolumeGrid>& boxes){
        // Each GPU pass holds at most one slab per region. Two shared
        // layers carry the surface-net frontier across consecutive passes.
        vector<Batch> batches(1);
        for(int i=0;i<int(boxes.size());i++){
            auto& box=boxes[i];
            int layers=box.layers();
            for(int z=0;z<box.dim[2]-2;z+=layers-2){
                auto dim=box.dim;dim[2]=min(layers,box.dim[2]-z);
                size_t n=box.plane()*dim[2];
                if(z||batches.back().count+n>residentLimit)batches.emplace_back();
                Batch& batch=batches.back();
                dim[3]=int(batch.count);
                auto from=box.first;from[2]+=z;
                batch.slabs.push_back({i,from,dim});
                batch.count+=n;
            }
        }
        return batches;
    }
};
