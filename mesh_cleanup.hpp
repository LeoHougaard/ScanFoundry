// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "store.hpp"
#include <unordered_map>

namespace cleanup {
using Faces=vector<cv::Vec3i>;

// A tracking disc can produce a shallow halo that connects to a wall
// during fusion. Identify repeated annuli only on a verified plate and
// only in the main-part crop. A nearby raised wall protects its foot.
struct PlateRings {
    struct Ring {
        V center;
        int core=0,hits=0,frames=0,last=-1;
        int arcs[12]={};
        bool confirmed=false;
    };
    vector<vector<Ring>> tags;
    cv::Mat raised;
    void start(const Capture& cap,M grid,V origin){
        if(cap.world.size()<5||cap.world.size()>48)return;
        tags.resize(1+cap.passTargets.size());
        for(size_t i=0;i<tags.size();i++){
            const auto& markers=i?cap.passTargets[i-1]:cap.world;
            if(markers.size()<5||markers.size()>48)continue;
            for(auto p:markers){
                V q=grid*(p-origin);
                if(abs(q[2])<.6)tags[i].push_back({q});
            }
        }
        raised=cv::Mat::zeros(512,512,CV_8U);
    }
    static cv::Point bin(V p){return {int(256+3*p[0]),int(256+3*p[1])};}
    void observe(V p,int pass,int frame){
        if(tags.empty()||unsigned(pass)>=tags.size()||p[2]<.7||p[2]>7||
           abs(p[0])>70||abs(p[1])>70)return;
        if(p[2]>=2.05){
            auto& n=raised.at<uchar>(bin(p));
            if(n<3)n++;
            return;
        }
        for(auto& r:tags[pass]){
            V d=p-r.center;double rr=d[0]*d[0]+d[1]*d[1];
            if(rr<1.2*1.2){r.core++;continue;}
            if(rr<1.7*1.7||rr>3.85*3.85)continue;
            if(r.last!=frame){r.frames++;r.last=frame;}
            r.arcs[clamp(int(6.+atan2(d[1],d[0])*6./CV_PI),0,11)]++;
            r.hits++;
        }
    }
    void finish(){
        if(tags.empty())return;
        for(auto& group:tags){
            int confirmed=0;
            for(auto& r:group){
                int arcs=int(count_if(begin(r.arcs),end(r.arcs),[](int n){return n>=2;}));
                r.confirmed=r.hits>=24&&r.frames>=5&&arcs>=4&&r.core*12<r.hits;
                confirmed+=r.confirmed;
            }
            if(confirmed<3)group.clear();
        }
        cv::dilate(raised>=2,raised,cv::getStructuringElement(cv::MORPH_ELLIPSE,{5,5}));
    }
    bool reject(V p,int pass)const{
        if(tags.empty()||unsigned(pass)>=tags.size()||p[2]<.7||p[2]>1.90||
           abs(p[0])>70||abs(p[1])>70||raised.at<uchar>(bin(p)))return false;
        for(auto& r:tags[pass])if(r.confirmed){
            V d=p-r.center;
            double rr=d[0]*d[0]+d[1]*d[1];
            if(rr>=1.25*1.25&&rr<4.35*4.35)return true;
        }
        return false;
    }
};

// A raised ring around a tracking sticker can survive the plate cut.
// Only remove whole disconnected rings in a single-part crop. Never
// punch marker-shaped holes into the main part or cut attached feet.
template<class Root>
int removeTags(const Cloud& points,Root root,int main,vector<int>& sizes,
               const Points& tags,V center,V normal){
    struct Ring {int marker=-1;unsigned quarters=0;bool valid=true;};
    unordered_map<int,Ring> rings;
    V x=cv::normalize(normal.cross(V(0,1,0)));
    if(length(x)<.99)x=cv::normalize(normal.cross(V(1,0,0)));
    V y=normal.cross(x);
    for(int i=0;i<int(points.size());i++){
        int k=root(i);if(k==main||!sizes[k])continue;
        auto& r=rings[k];if(!r.valid)continue;
        V p=points[i];
        double h=(p-center).dot(normal);
        if(h<.55||h>2.20){r.valid=false;continue;}
        if(r.marker<0){
            double nearest=1e9;
            for(int j=0;j<int(tags.size());j++){
                V d=p-tags[j];
                if(d.dot(d)<nearest){nearest=d.dot(d);r.marker=j;}
            }
        }
        if(r.marker<0){r.valid=false;continue;}
        V rel=p-tags[r.marker];
        double u=x.dot(rel),v=y.dot(rel),rr=u*u+v*v;
        if(rr<1.25*1.25||rr>5.5*5.5){r.valid=false;continue;}
        r.quarters|=1u<<(int(u>0)+2*int(v>0));
    }
    int removed=0;
    for(auto& [k,r]:rings)if(r.valid&&r.quarters==15){sizes[k]=0;removed++;}
    return removed;
}

// Collect just the neighborhoods that need work, even on multi-million
// triangle meshes. No quadratic scan through all faces per short edge.
struct Rings {
    vector<int> id;
    vector<vector<int>> faces;
    explicit Rings(size_t n):id(n,-1){}
    void add(int i){if(id[i]<0){id[i]=int(faces.size());faces.emplace_back();}}
    void index(const Faces& input){
        for(int i=0;i<int(input.size());i++)for(int v:input[i].val)
            if(id[v]>=0)faces[id[v]].push_back(i);
    }
};

// At a grid corner two crossings may be almost coincident. Only merge
// actual mesh edges. Do not weld nearby, unconnected surfaces together.
inline int shortEdges(Cloud& points,Faces& faces,double pitch){
    float limit=float(min(.036,.20*pitch));
    struct Edge {int a,b;float distance2;};
    vector<Edge> candidates;
    Rings rings(points.size());
    for(auto f:faces)for(int k=0;k<3;k++){
        int a=f[k],b=f[(k+1)%3];if(a>b)swap(a,b);
        P d=points[a]-points[b];float d2=d.dot(d);
        if(d2>=limit*limit)continue;
        candidates.push_back({a,b,d2});rings.add(a);rings.add(b);
    }
    if(candidates.empty())return 0;
    sort(candidates.begin(),candidates.end(),[](const Edge& a,const Edge& b){
        return tie(a.distance2,a.a,a.b)<tie(b.distance2,b.a,b.b);
    });
    rings.index(faces);
    vector<uchar> locked(points.size());
    int merged=0;
    for(auto [a,b,len]:candidates){
        if(locked[a]||locked[b])continue;
        auto& fa=rings.faces[rings.id[a]];auto& fb=rings.faces[rings.id[b]];
        if(min(fa.size(),fb.size())<2||max(fa.size(),fb.size())>24)continue;
        P center=(points[a]+points[b])*.5f;
        auto neighbors=[&](int v,int other,const vector<int>& incident,vector<int>& adj){
            int shared=0;
            for(int id:incident){
                auto f=faces[id];
                int k=f[0]==v?0:f[1]==v?1:2;
                int x=f[(k+1)%3],y=f[(k+2)%3];
                if(locked[x]||locked[y])return -1;
                adj.push_back(x);adj.push_back(y);
                if(x==other||y==other){shared++;continue;}
                P n=(points[x]-points[v]).cross(points[y]-points[v]);
                P m=(points[x]-center).cross(points[y]-center);
                // Reject flips, material changes in angle, or a collapse
                // that would produce a new sliver in the surrounding ring.
                if(m.dot(m)<.36f*n.dot(n)||m.dot(n)<.966f*sqrt(m.dot(m)*n.dot(n)))return -1;
            }
            sort(adj.begin(),adj.end());
            int boundary=0;
            for(size_t i=0,j;i<adj.size();i=j){
                for(j=i+1;j<adj.size()&&adj[j]==adj[i];j++){}
                if(j-i>2)return -1;
                boundary+=j-i==1;
            }
            adj.erase(unique(adj.begin(),adj.end()),adj.end());
            if((shared==1&&boundary==2)||(shared==2&&!boundary))return shared;
            return -1;
        };
        vector<int> aa,bb;
        int shared=neighbors(a,b,fa,aa);
        if(shared<0||neighbors(b,a,fb,bb)!=shared)continue;
        // Link condition. A closed tetrahedron is the exceptional case.
        int common=0;
        for(int x:aa)common+=binary_search(bb.begin(),bb.end(),x);
        if(common!=shared||(shared==2&&max(aa.size(),bb.size())==3))continue;
        for(int v:aa)locked[v]=1;
        for(int v:bb)locked[v]=1;
        points[a]=center;
        for(int id:fb)for(auto& k:faces[id].val)if(k==b)k=a;
        merged++;
    }
    auto last=remove_if(faces.begin(),faces.end(),[](cv::Vec3i f){
        return f[0]==f[1]||f[0]==f[2]||f[1]==f[2];
    });
    faces.erase(last,faces.end());
    return merged;
}

// A hole can leave several independent boundary arcs touching at just
// one vertex. Give each connected fan its own index at the same position.
inline int splitFans(Cloud& points,Faces& faces,const vector<int>& boundary){
    Rings rings(points.size());
    for(int i=0;i<int(boundary.size());i++)if(boundary[i]>2)rings.add(i);
    if(rings.faces.empty())return 0;
    rings.index(faces);
    int added=0;
    for(int i=0;i<int(boundary.size());i++)if(boundary[i]>2){
        auto& local=rings.faces[rings.id[i]];
        auto& f=faces;
        // Visit faces sharing an edge incident to i, one fan at a time.
        for(int fan=0;!local.empty();fan++){
            int v=i;
            if(fan){v=int(points.size());P pos=points[i];points.push_back(pos);added++;}
            vector<int> todo{local.back()};local.pop_back();
            while(!todo.empty()){
                auto& t=f[todo.back()];todo.pop_back();
                for(auto& p:t.val)if(p==i)p=v;
                for(int j=int(local.size())-1;j>=0;j--){
                    bool adjacent=false;
                    for(int a:t.val)if(a!=v)for(int b:f[local[j]].val)adjacent|=a==b;
                    if(!adjacent)continue;
                    todo.push_back(local[j]);local[j]=local.back();local.pop_back();
                }
            }
        }
    }
    return added;
}
}
