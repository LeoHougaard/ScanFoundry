// SPDX-License-Identifier: AGPL-3.0-or-later
#pragma once
#include "native.hpp"

namespace target {
// A contour after thresholding is a useful seed, but one-pixel steps and
// a stripe running across the sticker can move its ellipse centre. Locate
// local contrast crossings on the original rectified image instead.
inline double intensity(const cv::Mat& image,double x,double y){
    int i=int(x),j=int(y);
    double u=x-i,v=y-j;
    auto a=image.ptr<uchar>(j)+i,b=image.ptr<uchar>(j+1)+i;
    return (1-v)*(a[0]+u*(a[1]-a[0]))+v*(b[0]+u*(b[1]-b[0]));
}
inline double middle4(const double *p){
    double lo=min(min(p[0],p[1]),min(p[2],p[3]));
    double hi=max(max(p[0],p[1]),max(p[2],p[3]));
    return .5*(p[0]+p[1]+p[2]+p[3]-lo-hi);
}
inline bool refine(const cv::Mat& image,const cv::RotatedRect& ellipse,V& centre,double* radii=nullptr){
    using Row=cv::Vec<double,5>;
    static constexpr int count=64;
    static const auto ring=[]{
        array<cv::Vec2d,count> a{};
        for(int i=0;i<count;i++){
            double t=i*(2*CV_PI/count);
            a[i]={cos(t),sin(t)};
        }
        return a;
    }();
    double h=ellipse.size.height,w=ellipse.size.width,angle=ellipse.angle*(CV_PI/180);
    double x0=ellipse.center.x,y0=ellipse.center.y,c=cos(angle),s=sin(angle);
    double pad=.5*max(w,h)+5;
    if(x0<pad||y0<pad||x0>=image.cols-pad||y0>=image.rows-pad||w<4||h<4)return false;
    Row rows[count];double weights[count];int n=0,quadrants[4]={};
    for(int k=0;k<count;k++){
        double u=ring[k][0],v=ring[k][1];
        double x=(c*w*u-s*h*v)*.5,y=(s*w*u+c*h*v)*.5;
        double dx=c*h*u-s*w*v,dy=s*h*u+c*w*v,scale=1./sqrt(dx*dx+dy*dy);
        dx*=scale;dy*=scale;
        double p[16];
        for(int i=0;i<16;i++){
            double a=.5*i-3.5;
            p[i]=intensity(image,x0+x+dx*a,y0+y+dy*a);
        }
        double outside=middle4(p+12),contrast=middle4(p)-outside;
        if(contrast<11)continue;
        double threshold=outside+.4*contrast;
        double best=0,offset=0;
        for(int i=0;i<15;i++){
            if(p[i]<threshold||p[i+1]>=threshold)continue;
            double drop=p[i]-p[i+1];
            if(drop<=contrast*.08)continue;
            double t=.5*(i+(p[i]-threshold)/drop)-3.5;
            if(abs(t)>=2.25)continue;
            double score=drop/(1+t*t/2.25);
            if(score>best){best=score;offset=t;}
        }
        if(!best)continue;
        x+=offset*dx;y+=offset*dy;
        rows[n]={x*x,2*x*y,y*y,x,y};
        weights[n++]=1;quadrants[k/16]++;
    }
    if(n<36||*min_element(begin(quadrants),end(quadrants))<4)return false;
    // Robust implicit ellipse, centred at the seed. The gradient normalises
    // the algebraic residual to approximate distance in image pixels.
    Row coeff{};
    for(int iteration=0;iteration<4;iteration++){
        cv::Matx<double,5,5> normal=cv::Matx<double,5,5>::zeros();
        Row rhs{};
        for(int i=0;i<n;i++){
            for(int j=0;j<5;j++){
                double a=rows[i][j]*weights[i];
                rhs[j]+=a;
                for(int k=0;k<=j;k++)normal(j,k)+=a*rows[i][k];
            }
        }
        for(int j=0;j<5;j++)for(int k=0;k<j;k++)normal(k,j)=normal(j,k);
        if(!cv::solve(normal,rhs,coeff,cv::DECOMP_CHOLESKY))return false;
        if(iteration==3)break;
        double limit=iteration?.45:.8;
        for(int i=0;i<n;i++){
            const auto& r=rows[i];double x=r[3],y=r[4];
            double gx=2*(coeff[0]*x+coeff[1]*y)+coeff[3];
            double gy=2*(coeff[1]*x+coeff[2]*y)+coeff[4];
            double g=max(.0001,gx*gx+gy*gy),e=r.dot(coeff)-1;
            double q=1+e*e/(g*limit*limit);
            weights[i]=1./(q*q*g);
        }
    }
    double a=coeff[0],b=coeff[1],d=coeff[2],det=a*d-b*b;
    if(!(a>0 && det>1e-10))return false;
    double dx=(b*coeff[4]-d*coeff[3])/(2*det);
    double dy=(b*coeff[3]-a*coeff[4])/(2*det);
    if(!(dx*dx+dy*dy<=2.25))return false;
    if(radii)*radii=(1.-.5*(dx*coeff[3]+dy*coeff[4]))/sqrt(det);
    centre[0]+=dx;centre[1]+=dy;
    return true;
}

// In rectified stereo both eyes have the same optical axis. For a circle
// of radius r on a plane with unit normal n, triangulating its two ellipse
// centres returns C - (r^2/C.z) (I-n n^T) e_z. Solve the quadratic for
// C.z first. This is a tangential displacement, not a change of scale.
inline V circleCenter(V projected,V n,double radius){
    V tangent=V(0.,0.,1.)-n*n[2];
    double depth=.5*(projected[2]+sqrt(projected[2]*projected[2]+4.*radius*radius*tangent[2]));
    return projected+tangent*(radius*radius/depth);
}

// Check for an actual approximately 6 mm printed disc using the ellipse
// area on each side and the measured marker plane. The ellipse fit gives
// the product of its semi-axes. The tiny perspective area term (second
// order in radius/depth) is immaterial for this diameter check.
inline double diameter(V p,V n,double leftArea,double rightArea,double fx,double baseline){
    double dl=abs(n.dot(p)),dr=abs(n.dot(p-V(baseline,0.,0.)));
    if(min(dl,dr)<.2*p[2]||leftArea<=0||rightArea<=0)return 0.;
    double factor=2.*sqrt(p[2]*p[2]*p[2])/fx;
    double a=factor*sqrt(leftArea/dl),b=factor*sqrt(rightArea/dr);
    return abs(a-b)<.45?.5*(a+b):0.;
}
} // namespace target
