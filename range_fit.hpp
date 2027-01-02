// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "laser_model.hpp"

namespace optical {
// Cross-check stereo range on the original laser row. All other-frame
// depths come from the unmodified input. A correction never votes for a
// second correction and a run of same-exposure pixels gets just one vote.
struct RangeFit {
    static constexpr size_t limit=64000000;
    using Hit=cv::Vec4f;
    struct Beam {
        P p,d;
        int frame,id;
        float weight;
    };
    struct Instrument {
        float pivot=0,confidence=0;
    };
    // The projector pattern drifts slightly between runs. A local center
    // for each emitter removes this offset from the *confidence* estimate.
    // It is never subtracted from stereo disparity or used to set scale.
    static float measure(const Model& model,const vector<Hit>& samples,vector<Instrument>& out){
        struct Group {
            int n=0;
            double sum=0;
        };
        vector<Model::Match> link;
        double noise=0;size_t reliable=0;
        out.resize(samples.size());
        for(int i=0;i<int(samples.size());){
            int end=i;link.clear();
            array<Group,11> g{};
            while(end<int(samples.size())&&samples[end][3]==samples[i][3]){
                auto p=samples[end++];
                auto& m=link.emplace_back(model.match({p[0],p[1],p[2]}));
                if(m.line<0)continue;
                g[m.line].sum+=m.error;g[m.line].n++;
            }
            array<double,11> center{},w{},adjust{};
            for(int k=0;k<11;k++)center[k]=g[k].sum/max(1,g[k].n);
            for(int j=i;j<end;j++){
                auto& m=link[j-i];if(m.line<0)continue;
                double e=m.error-center[m.line],a=1./(1.+e*e*6.25);
                w[m.line]+=a;adjust[m.line]+=a*e;
            }
            for(int k=0;k<11;k++)center[k]+=adjust[k]/max(1.,w[k]);
            for(int j=i;j<end;j++){
                auto& m=link[j-i];if(m.line<0)continue;
                float e=abs(m.error-float(center[m.line]));
                float signal=1.f/(1.f+e*e*1.7f);
                float support=min(1.f,g[m.line].n/15.f);
                out[j]={m.pivot,.65f+(signal-.65f)*support};
                if(g[m.line].n>=5){noise+=min(.45f,1.f-signal);reliable++;}
            }
            i=end;
        }
        return reliable>=200?clamp(float((noise/reliable-.004)/.055),0.f,1.f):0.f;
    }

    struct Cache {
        struct Best {float distance;int candidate=-1;};
        vector<Best> perFrame;
        vector<int> used;
        explicit Cache(size_t frames):perFrame(frames){used.reserve(256);}
        void clear(){
            for(int i:used)perFrame[i].candidate=-1;
            used.clear();
        }
        void add(int id,int f,float distance){
            auto& slot=perFrame[f];
            if(slot.candidate<0)used.push_back(f);
            else if(slot.distance<=distance)return;
            slot={distance,id};
        }
    };
    // Image-space interpolation at the exact sight line of the query.
    // The weights reproduce constant and linear disparity fields without
    // displacing the query laterally. Require support bracketing the ray.
    struct Sums {
        float n=0,x=0,y=0,z=0,xx=0,yy=0,xy=0,xz=0,yz=0,ww=0;
        void add(float a,float b,float c,float w){
            n+=w;x+=w*a;y+=w*b;z+=w*c;
            xx+=w*a*a;yy+=w*b*b;xy+=w*a*b;xz+=w*a*c;yz+=w*b*c;ww+=w*w;
        }
        float count()const{return n*n/max(1.e-10f,ww);}
        bool predict(P& p,float spread=.0025f,float leverage=1.12f)const{
            if(n<.15f)return false;
            float u=xx*n-x*x,v=yy*n-y*y,c=xy*n-x*y,det=u*v-c*c;
            if(!(det>spread*(u+v)*n*n))return false;
            // Leverage at the query. A large value implies extrapolation
            // across a silhouette or into a gap in the observations.
            if(x*x*v+y*y*u-2*x*y*c>det*leverage)return false;
            float a=xz*n-x*z,b=yz*n-y*z;
            p[0]=(a*v-b*c)/det;p[1]=(b*u-a*c)/det;p[2]=(z-x*p[0]-y*p[1])/n;
            return p[0]*p[0]+p[1]*p[1]<4.f;
        }
    };
    struct Vote {
        float x,y,z,weight;
        P ray;
        int frame;
    };
    // Balance nearby directions. Repeated frames at virtually the same
    // bearing have correlated residuals on reflective surfaces. Estimate
    // angular density with a continuous 10 degree kernel; it is invariant
    // to which axis was used to orient the part.
    static void balance(Vote* votes,int n){
        const int m=min(n,12);
        float sum=0,scaled=0;
        for(int i=0;i<n;i++){
            float mass=1.f;
            for(int j=0;j<m;j++){
                int other=(j*n+n/2)/m;
                float a=max(0.f,1.f-65.f*(1.f-votes[i].ray.dot(votes[other].ray)));
                mass+=a*a;
            }
            sum+=votes[i].weight;
            votes[i].weight/=sqrtf(mass);
            scaled+=votes[i].weight;
        }
        float scale=sum/max(scaled,1.e-7f);
        for(int i=0;i<n;i++)votes[i].weight*=scale;
    }
    struct Update {float depth=0,weight=1;};
    Update estimate(const Beam& source,const Cache& cache)const{
        Update result;
        if(cache.used.size()<5)return result;
        const P& ray=source.d;
        P up=fabs(ray[1])<.85f?P(0,1,0):P(1,0,0);
        P x=ray.cross(up);x*=1.f/sqrtf(x.dot(x));
        P y=ray.cross(x);
        constexpr int capacity=64;
        Vote samples[capacity];
        int n=0;
        const int count=int(cache.used.size());
        float window=clamp(count*.14f,1.35f,10.f);
        Sums sums;
        for(int j=0;j<min(count,capacity);j++){
            int i=cache.used[size_t(j)*max(count,capacity)/capacity];
            const auto& b=beams[cache.perFrame[i].candidate];
            P v=b.p-source.p;
            float u=x.dot(v),t=y.dot(v),d=ray.dot(v);
            float a=(u*u+t*t)*window+1.f;
            float w=b.weight/(a*a);
            samples[n++]={u,t,d,w,b.d,b.frame};
        }
        balance(samples,n);
        for(int i=0;i<n;i++){
            auto& s=samples[i];sums.add(s.x,s.y,s.z,s.weight);
        }
        P fit;
        Sums radius;float rz=0,rr=0;
        if(!sums.predict(fit))return result;
        for(int pass=0;pass<2;pass++){
            P normal=ray-x*fit[0]-y*fit[1];
            float inv=1.f/sqrtf(normal.dot(normal));
            Sums next;
            for(int i=0;i<n;i++){
                auto& s=samples[i];
                float cosine=normal.dot(s.ray)*inv;
                if(cosine<.20f)continue;
                float e=(s.z-fit[0]*s.x-fit[1]*s.y-fit[2])*inv;
                float k=pass?6.f:4.2f;
                float w=s.weight/(1.f+k*k*e*e)/(.6f+cosine*cosine);
                next.add(s.x,s.y,s.z,w);
                if(pass){
                    float r=s.x*s.x+s.y*s.y;
                    radius.add(s.x,s.y,r,w);
                    rz+=w*r*s.z;rr+=w*r*r;
                }
            }
            if(!next.predict(fit))return result;
            sums=next;
        }
        float effective=sums.count();
        if(effective<3.8f)return result;
        P normal=ray-x*fit[0]-y*fit[1];
        normal*=1.f/sqrtf(normal.dot(normal));
        float front=normal.dot(ray);
        float weight=0,scatter=0,angles=0,split[2]{},dif[2]{};
        int others=0,stable=0;
        float supported=0;
        for(int i=0;i<n;i++){
            auto& s=samples[i];
            if(normal.dot(s.ray)<.2f)continue;
            float raw=s.z-fit[0]*s.x-fit[1]*s.y-fit[2],e=raw*front;
            if(fabs(e)>.37f)continue;
            float c=normal.dot(s.ray);
            float w=s.weight/(1.f+25.f*e*e)/(.6f+c*c);
            if(tracked[s.frame]){stable++;supported+=w;}
            if(s.ray.dot(ray)<.99863f){angles+=w;others++;} // three degrees
            weight+=w;scatter+=w*e*e;
            int group=(s.frame*2654435761u)>>31;
            dif[group]+=w*e;split[group]+=w;
        }
        if(stable<4||supported<.45f*weight||others<3||angles<weight*.12f||weight<.14f||
           scatter>.027f*weight||min(split[0],split[1])<.09f*weight||
           fabs(dif[0]/split[0]-dif[1]/split[1])>.165f)return result;
        // If there is enough angular support, remove the leading
        // finite-aperture bias with a radial second moment. This lets
        // the sampled profile bend over a cylinder or a shallow engraving.
        float offset=fit[2];
        P moments;
        if(effective>6.f&&radius.predict(moments)){
            float cov=rz-fit[0]*radius.xz-fit[1]*radius.yz-fit[2]*radius.z;
            float var=rr-moments[0]*radius.xz-moments[1]*radius.yz-moments[2]*radius.z;
            float fraction=clamp((effective-5.f)*.07f,0.f,.83f);
            if(var>.00035f*radius.n){
                float curve=moments[2]*cov/var;
                offset-=fraction*clamp(curve,-.070f,.070f);
            }
        }
        if(abs(offset)>.58f)return result;
        float gain=effective/(effective+1.15f*source.weight);
        result.depth=offset*gain;
        result.weight=1.15f+min(.90f,effective/20.f);
        return result;
    }

    int eligible=0,adjusted=0,verifiedVertices=0,localVertices=0,fineVertices=0,checkedCurves=0,stableFrames=0;
    bool trackingWeak=false;
    float largest=0;
    double mean=0;
    vector<float> weights;
    vector<unsigned char> tracked;
    vector<Beam> beams;
    vector<int> start;
    vector<Instrument> optics;
    int nx=0,ny=0,nz=0,views=0;
    P lo{},hi{};
    float width=.8f;
    float strength=0,pivotMean=0;
    int index(P a)const{
        P p=(a-lo)*(1.f/width);
        return (int(p[0])+2)+nx*((int(p[1])+2)+ny*(int(p[2])+2));
    }
    void prepare(const Model& model,const vector<Hit>& samples,const vector<Hit>& poses,const vector<Frame>& frames){
        if(samples.size()<500||samples.size()>limit||frames.size()<8)return;
        views=int(frames.size());
        // A noisy registration can displace a whole sweep coherently.
        // Require several well localized views in a local estimate.
        tracked.resize(views);
        for(int i=0;i<views;i++)tracked[i]=frames[i].hasFit&&frames[i].error<=.20;
        stableFrames=int(count(tracked.begin(),tracked.end(),1));
        trackingWeak=stableFrames<max(6,views/4);
        if(trackingWeak)return;
        // Estimate noise from repeated stripe measurements only. A short
        // or missing stripe is not evidence of depth noise.
        strength=measure(model,samples,optics);
        if(strength==0)return;
        auto point=[&](Hit p){
            int k=int(p[3])*3;p[3]=1;
            return P(poses[k].dot(p),poses[k+1].dot(p),poses[k+2].dot(p));
        };
        lo=P::all(1.e8f);hi=-lo;
        for(auto& p:samples){
            P q=point(p);
            for(int j=0;j<3;j++){lo[j]=min(q[j],lo[j]);hi[j]=max(q[j],hi[j]);}
        }
        auto size=[&](int j){return 6+int((hi[j]-lo[j])/width);};
        nx=size(0);ny=size(1);nz=size(2);
        size_t bins=size_t(nx)*ny*nz;
        if(bins>24000000)return;
        start.assign(bins+1,0);
        for(size_t i=0;i<samples.size();i++)
            if(optics[i].pivot>0)start[index(point(samples[i]))]++;
        partial_sum(start.begin(),start.end(),start.begin());
        eligible=start.back();
        beams.resize(eligible);
        weights.assign(samples.size(),1.f);
        double pivotSum=0;
        for(int i=int(samples.size())-1;i>=0;i--){
            const auto& a=optics[i];
            if(a.pivot<=0)continue;
            pivotSum+=a.pivot;
            auto h=samples[i];
            int frame=int(h[3]),k=3*frame;
            P p=point(h);
            P eye(poses[k][3]+poses[k][0]*a.pivot,poses[k+1][3]+poses[k+1][0]*a.pivot,
                  poses[k+2][3]+poses[k+2][0]*a.pivot);
            P d=p-eye;d*=1.f/sqrtf(d.dot(d));
            float quality=frames[frame].hasFit?1.f/(1.f+float(frames[frame].fitVariance())*10.f):.65f;
            // A pixel of disparity noise costs Z^2 / (f B) in mm.
            // Temper the inverse variance because tracking also adds noise.
            float z=275.f/h[2];
            quality*=clamp(z*z*z,.5f,1.7f);
            weights[i]=a.confidence*.58f;
            beams[--start[index(p)]]={p,d,frame,i,a.confidence*quality};
        }
        if(eligible)pivotMean=float(pivotSum/eligible);
    }
    // Test the squared distance to a neighboring bin before examining
    // its returns. The padding absorbs float rounding at cell boundaries.
    struct Reach {
        float cost[3][5];
        Reach(P p,float width){
            for(int j=0;j<3;j++){
                float local=p[j]-int(p[j]*(1.f/width))*width;
                for(int i=-2;i<=2;i++){
                    float d=max(0.f,max(i*width-local,local-(i+1)*width)-.001f);
                    cost[j][i+2]=d*d;
                }
            }
        }
        float distance(int x,int y,int z)const{
            return cost[0][x+2]+cost[1][y+2]+cost[2][z+2];
        }
    };
    void adjustPoints(const Model& model,vector<Hit>& samples){
        if(!eligible)return;
        // Evaluate contiguous spatial neighborhoods against immutable
        // beams, while each worker owns a different set of output rows.
        cv::parallel_for_(cv::Range(0,eligible),[&](cv::Range range){
            Cache cache(views);
            for(int i=range.start;i<range.end;i++){
                const auto& b=beams[i];int id=index(b.p);
                cache.clear();
                Reach bounds(b.p-lo,width);
                auto collect=[&](int reach,float radius,float side){
                    for(int z=-reach;z<=reach;z++)for(int y=-reach;y<=reach;y++)for(int x=-reach;x<=reach;x++){
                        if(bounds.distance(x,y,z)>radius*radius)continue;
                        int k=id+x+nx*(y+ny*z);
                        int first=start[k],end=start[k+1],stride=1+(end-first)/54;
                        for(int at=first+(k%stride);at<end;at+=stride){
                            const auto& a=beams[at];if(a.frame==b.frame)continue;
                            P d=a.p-b.p;
                            float length2=d.dot(d);
                            if(length2>=radius*radius)continue;
                            float depth=b.d.dot(d);
                            float side2=length2-depth*depth;
                            if(side2>side*side||a.d.dot(b.d)<.24f)continue;
                            cache.add(at,a.frame,side2+.03f*depth*depth);
                        }
                    }
                };
                collect(1,width,.66f);
                if(cache.used.size()<13)collect(2,1.30f,1.15f);
                auto proposal=estimate(b,cache);
                proposal.depth*=strength;
                if(!proposal.depth)continue;
                auto& h=samples[b.id];float pivot=optics[b.id].pivot;
                P ray(h[0]-pivot,h[1],h[2]);
                float fraction=proposal.depth/sqrtf(ray.dot(ray));
                float pixels=float(model.fx*model.baseline)*abs(fraction)/((1+fraction)*h[2]);
                if(!(pixels<=1.3f))continue;
                weights[b.id]=optics[b.id].confidence*proposal.weight;
                h[0]+=ray[0]*fraction;h[1]+=ray[1]*fraction;h[2]+=ray[2]*fraction;
                optics[b.id].confidence=abs(proposal.depth);
                optics[b.id].pivot=-1;
            }
        });
        for(auto& a:optics)if(a.pivot<0){
            adjusted++;mean+=a.confidence;largest=max(largest,a.confidence);
        }
        if(adjusted)mean/=adjusted;
    }
    // Minimum spacing exaggerates noise if a lone, deep outlier can win
    // its own voxel. Check such observations before spacing. Use the
    // original samples for this test, never a neighbor's corrected depth.
    // A supported rim can still survive without a depth correction.
    int unsupported=0;
    void checkSpacing(){
        if(adjusted<max(200,eligible/10))return;
        cv::parallel_for_(cv::Range(0,eligible),[&](cv::Range range){
            Cache cache(views);
            for(int i=range.start;i<range.end;i++){
                const Beam& b=beams[i];
                if(optics[b.id].pivot<0)continue;
                int id=index(b.p);
                cache.clear();
                for(int z=-1;z<=1;z++)for(int y=-1;y<=1;y++)for(int x=-1;x<=1;x++){
                    int k=id+x+nx*(y+ny*z);
                    int stride=1+(start[k+1]-start[k])/192;
                    for(int at=start[k]+k%stride;at<start[k+1];at+=stride){
                        const auto& a=beams[at];
                        if(a.frame==b.frame||a.d.dot(b.d)<.24f)continue;
                        P d=a.p-b.p;
                        float d2=d.dot(d);
                        if(d2<width*width)cache.add(at,a.frame,d2);
                    }
                }
                int around=0,close=0,cross=0,verified=0,nearby=0;
                for(int frame:cache.used){
                    const auto& loc=cache.perFrame[frame];
                    const auto& a=beams[loc.candidate];
                    bool checked=optics[a.id].pivot<0;
                    around+=checked;
                    if(loc.distance<.32f*.32f)nearby++;
                    if(loc.distance>.20f*.20f)continue;
                    close++;
                    verified+=checked;
                    cross+=a.d.dot(b.d)<.99863f;
                }
                bool supported=around>=4?(close>=2&&verified>=1&&cross)||(close>=4&&cross>=2):
                                           nearby>=2;
                if(!supported)weights[b.id]=0;
            }
        });
        unsupported=int(count(weights.begin(),weights.end(),0.f));
    }
    // The GPU grid decides connectivity. Evaluate the actual camera
    // measurements a second time at the visible mesh location without
    // passing them through the cell centroids. A depth error displaces an
    // oblique sample sideways as well. Intersect its beam with the query's
    // tangent before comparing lateral positions, keeping the signed range.
    bool vertex(P p,P normal,Cache& cache,float prior,float& delta,P& response)const{
        if(!eligible)return false;
        for(int j=0;j<3;j++)if(p[j]<lo[j]-.001f||p[j]>hi[j]+.001f)return false;
        cache.clear();
        int id=index(p);Reach bounds(p-lo,width);
        for(int z=-1;z<=1;z++)for(int y=-1;y<=1;y++)for(int x=-1;x<=1;x++){
            if(bounds.distance(x,y,z)>width*width)continue;
            int k=id+x+nx*(y+ny*z);
            int first=start[k],end=start[k+1],stride=1+(end-first)/116;
            for(int at=first+(k%stride);at<end;at+=stride){
                const auto& a=beams[at];
                P d=a.p-p;
                if(d.dot(d)>width*width)continue;
                float incidence=-a.d.dot(normal);
                if(incidence<.28f)continue;
                float e=d.dot(normal);
                if(abs(e)>.45f)continue;
                P foot=d+a.d*(e/incidence);
                float gap=foot.dot(foot);
                if(gap>1.18f*1.18f)continue;
                cache.add(at,a.frame,gap+.08f*e*e);
            }
        }
        const int count=int(cache.used.size());
        if(count<6)return false;
        P u=normal.cross(abs(normal[1])<.85f?P(0,1,0):P(1,0,0));
        u*=1.f/sqrtf(u.dot(u));P v=normal.cross(u);
        constexpr int maximum=160;
        int n=min(count,maximum);
        Vote samples[maximum];
        float aperture=clamp(.015f*n,.54f,.85f);
        for(int j=0;j<n;j++){
            int f=cache.used[size_t(j)*count/n];
            const auto& a=beams[cache.perFrame[f].candidate];
            P d=a.p-p;
            float e=d.dot(normal);
            float cos=-a.d.dot(normal);
            P foot=d+a.d*(e/cos);
            float x=foot.dot(u),y=foot.dot(v);
            float k=1.f+aperture*(x*x+y*y);
            float w=a.weight/((.8f+cos*cos)*k*k);
            samples[j]={x,y,e,w,a.d,f};
        }
        balance(samples,n);
        P fit={0,0,prior};
        Sums range,radial;
        float rr=0,rz=0;
        for(int pass=0;pass<3;pass++){
            Sums next;
            float scale=pass==0?3.5f:pass==1?5.f:6.2f;
            for(int j=0;j<n;j++){
                auto& s=samples[j];
                float e=(s.z-fit[2]-s.x*fit[0]-s.y*fit[1])*scale;
                float w=s.weight/(1.f+e*e);
                next.add(s.x,s.y,s.z,w);
                if(pass==2){
                    float r=s.x*s.x+s.y*s.y;
                    radial.add(s.x,s.y,r,w);rr+=w*r*r;rz+=w*r*s.z;
                }
            }
            if(!next.predict(fit))return false;
            range=next;
        }
        float effective=range.count();
        if(effective<4.f||fit[0]*fit[0]+fit[1]*fit[1]>.55f||abs(fit[2])>.165f)return false;
        float weight=0,scatter=0,split[2]{},dif[2]{};
        int stable=0;float supported=0;
        Sums sharp,wide[2],fineHalf[2];
        P direction{};
        for(int i=0;i<n;i++){
            auto& s=samples[i];
            float e=s.z-fit[0]*s.x-fit[1]*s.y-fit[2];
            if(fabs(e)>.34f)continue;
            float w=s.weight/(1.f+36.f*e*e);
            if(tracked[s.frame]){stable++;supported+=w;}
            weight+=w;scatter+=w*e*e;direction+=w*s.ray;
            int group=(s.frame*2654435761u)>>31;
            dif[group]+=w*e;split[group]+=w;
            float k=1.f+22.f*(s.x*s.x+s.y*s.y);
            float narrow=s.weight/((1.f+15.f*e*e)*k*k);
            sharp.add(s.x,s.y,s.z,narrow);
            wide[group].add(s.x,s.y,s.z,w);
            fineHalf[group].add(s.x,s.y,s.z,narrow);
        }
        if(stable<5||supported<.45f*weight||weight<.2f||direction.dot(direction)>.9993f*weight*weight||
           min(split[0],split[1])<.09f*weight||scatter>.0225f*weight)return false;
        float disagreement=fabs(dif[0]/split[0]-dif[1]/split[1]);
        if(disagreement>.135f)return false;
        // Compare a broad and a narrow aperture at the same ray. A
        // repeatable depth change inside the aperture warrants a finer
        // estimate. Shrink the difference according to frame variance.
        float offset=fit[2];
        P moments,fine;
        float uncertainty=scatter/weight;
        if(effective>7&&radial.predict(moments)){
            float cov=rz-fit[0]*radial.xz-fit[1]*radial.yz-fit[2]*radial.z;
            float var=rr-moments[0]*radial.xz-moments[1]*radial.yz-moments[2]*radial.z;
            if(var>.00035f*radial.n){
                float bend=-moments[2]*cov/var;
                float noise=uncertainty*radial.n/(var*effective)*moments[2]*moments[2];
                float gain=bend*bend/(bend*bend+2.f*noise+.00004f);
                offset+=gain*clamp(bend,-.075f,.075f);
            }
        }
        float close=sharp.count();
        float gain=clamp((effective-3.f)*.075f,.16f,.96f)*clamp(1.5f-8.f*disagreement,0.f,1.f);
        gain*=clamp((supported/weight-.45f)*3.f,0.f,1.f);
        // A long, slow sweep can contain many frames at the same bearing.
        // Reduce the influence of a small baseline or a noisy prediction.
        float spread=max(0.f,1.f-direction.dot(direction)/(weight*weight));
        float variance=uncertainty/max(1.f,effective-3.f);
        gain*=clamp((spread-.001f)/.018f,0.f,1.f)*clamp((.0036f-variance)/.0027f,0.f,1.f);
        if(gain<.05f)return false;
        float fineRange=offset;
        if(close>=5&&sharp.predict(fine)){
            float change=fine[2]-offset;
            fineRange+=clamp(change,-.115f,.115f);
            float signal=clamp(1.f-1.6f*uncertainty/(close*(change*change+.000025f)),0.f,1.f);
            offset+=signal*clamp(change,-.06f,.06f);
            P a,b,c,d;
            if(wide[0].predict(a)&&wide[1].predict(b)&&fineHalf[0].predict(c)&&fineHalf[1].predict(d)&&
               fineHalf[0].count()>2.5f&&fineHalf[1].count()>2.5f){
                float l=clamp(c[2]-a[2],-.14f,.14f);
                float r=clamp(d[2]-b[2],-.14f,.14f);
                response[1]=2.f*l*r;
                response[2]=l*l+r*r+.000025f;
            }
        }
        delta=prior+strength*gain*clamp(offset-prior,-.1f,.1f);
        response[0]=prior+strength*gain*clamp(fineRange-prior,-.11f,.11f)-delta;
        return true;
    }
    void release(){
        vector<Instrument>().swap(optics);vector<float>().swap(weights);
        vector<unsigned char>().swap(tracked);
        vector<Beam>().swap(beams);vector<int>().swap(start);
    }
};
}
