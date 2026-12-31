// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "native.hpp"

// A single cube can contain separate sheets. An ambiguous grid face must
// be resolved identically in both of its cubes or the mesh crosses itself.
struct SurfaceNets {
    using Links=array<int,12>;
    vector<Links> split;
    vector<int> ids;
    int row=0;
    // Drop the bit corresponding to the edge direction.
    static constexpr int edge(int axis,int start){
        return 4*axis+(start&((1<<axis)-1))+((start>>(axis+1))<<axis);
    }
    int vertex(int id,int axis,int start)const{
        return id>=-1?id:split[-id-2][edge(axis,start)];
    }
    // A fixed diagonal creates needles on slanted cells. Prefer the pair
    // with the better worst triangle and more consistent orientation.
    // This changes connectivity only. Both choices use the measured sites.
    static float quality(P a,P b,P c,P d){
        P ab=b-a,ac=c-a,ad=d-a,bc=c-b,cd=d-c;
        P n=ab.cross(ac),m=ac.cross(ad);
        float u=ab.dot(ab)+ac.dot(ac)+bc.dot(bc);
        float v=ad.dot(ad)+ac.dot(ac)+cd.dot(cd);
        float s=n.dot(n),t=m.dot(m),p=n.dot(m);
        if(min(s,t)<1.e-23f)return -2.f;
        float cosine=p/sqrt(s*t);
        if(cosine<0)return cosine;
        return min(s/(u*u),t/(v*v))*(.5f+.5f*cosine);
    }
    int cube(const float d[8],P corner,float step,Cloud& out){
        static constexpr int start[3][4]={{0,2,4,6},{0,1,4,5},{0,1,2,3}};
        Links parent;parent.fill(-1);
        P sites[12];int count=0;
        for(int axis=0;axis<3;axis++)for(int k=0;k<4;k++){
            int i=start[axis][k],e=4*axis+k;
            float a=d[i],b=d[i|(1<<axis)];
            if(a>3||b>3||(a<0)==(b<0))continue;
            P p(float(i&1),float((i>>1)&1),float(i>>2));
            p[axis]+=a/(a-b);
            sites[e]=p;parent[e]=e;count++;
        }
        if(!count)return -1;
        auto root=[&](int k){while(parent[k]!=k)k=parent[k];return k;};
        auto link=[&](int a,int b){parent[root(a)]=root(b);};
        for(int normal=0;normal<3;normal++)for(int side=0;side<2;side++){
            int c=side<<normal,u=(normal+1)%3,v=(normal+2)%3;
            int i=c|(1<<u),j=c|(1<<v);
            int around[]={edge(u,c),edge(v,i),edge(u,j),edge(v,c)};
            int active[4],n=0;
            for(int e:around)if(parent[e]>=0)active[n++]=e;
            if(n==2)link(active[0],active[1]);
            if(n==4){
                // Bilinear saddle test. Both cells share this exact face.
                if(d[c]*d[i|j]>=d[i]*d[j]){
                    link(active[0],active[1]);link(active[2],active[3]);
                }else{
                    link(active[0],active[3]);link(active[1],active[2]);
                }
            }
        }
        Links ids;ids.fill(-1);
        int first=int(out.size());
        for(int i=0;i<12;i++)if(parent[i]==i){
            P sum{};int n=0;
            for(int j=0;j<12;j++)if(parent[j]>=0&&root(j)==i){
                sum+=sites[j];ids[j]=int(out.size());n++;
            }
            out.push_back(corner+sum*(step/n));
        }
        if(int(out.size())==first+1)return first;
        split.push_back(ids);return -1-int(split.size());
    }
    void extract(const vector<float>& volume,cv::Vec4i dim,cv::Vec3i first,float step,
                 Cloud& points,vector<cv::Vec3i>& faces){
        int dx=dim[0],dy=dim[1],dz=dim[2],plane=dx*dy;
        int stride[]={1,dx,plane};
        // Adjacent slabs share two field layers. Keep the vertex IDs from
        // the last layer of cubes across calls, including ambiguous cubes.
        // Each cube and edge is visited exactly once in global z order.
        if(ids.empty())ids.assign(2*plane,-1);
        for(int z=1;z<dz-1;z++){
            row=plane-row;
            fill(ids.begin()+row,ids.begin()+row+plane,-1);
            for(int y=1;y<dy-1;y++)for(int x=1;x<dx-1;x++){
                int idx=z*plane+y*dx+x;
                auto p=volume.data()+idx;
                // A cube with an unknown first corner may still support
                // an edge on either of its opposite faces.
                if(p[0]>3&&p[1]>3&&p[dx]>3&&p[dx+1]>3&&p[plane]>3&&
                   p[plane+1]>3&&p[plane+dx]>3&&p[plane+dx+1]>3)continue;
                float d[]={p[0],p[1],p[dx],p[dx+1],p[plane],p[plane+1],p[plane+dx],p[plane+dx+1]};
                bool neg=false,pos=false;
                for(float a:d){neg|=a<0;pos|=a>=0&&a<=3;}
                if(!neg||!pos)continue;
                int id=cube(d,P(float(x+first[0]),float(y+first[1]),float(z+first[2]))*step,step,points);
                int slot=row+y*dx+x;
                ids[slot]=id;
                if(id==-1||d[0]>3)continue;
                for(int a=0;a<3;a++){
                    float b=d[1<<a];
                    if(b>3||(d[0]<0)==(b<0))continue;
                    int u=(a+1)%3,v=(a+2)%3;
                    if(d[0]>=0)swap(u,v);
                    int i=vertex(id,a,0);
                    int j=vertex(ids[(slot+2*plane-stride[u])%(2*plane)],a,1<<u);
                    int k=vertex(ids[(slot+2*plane-stride[u]-stride[v])%(2*plane)],a,(1<<u)|(1<<v));
                    int l=vertex(ids[(slot+2*plane-stride[v])%(2*plane)],a,1<<v);
                    if(min({i,j,k,l})<0)continue;
                    if(quality(points[j],points[k],points[l],points[i])>
                       quality(points[i],points[j],points[k],points[l])){
                        faces.push_back({j,k,l});faces.push_back({j,l,i});
                    }else{
                        faces.push_back({i,j,k});faces.push_back({i,k,l});
                    }
                }
            }
        }
    }
};
