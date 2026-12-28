// Diagnostic port of the ODP 3D Burger ENO2 + RK2 step. Compile with --fmad=false.
#include <cuda_runtime.h>
#include <cmath>
#include <utility>
#include <cstdio>
__device__ float2 eno(float a,float b,float u,float c,float d,float inv,float s){
    float l=(u-b)+(a-b), m=(b-u)+(c-u), r=(u-c)+(d-c);
    float dl=fabsf(l*s), dm=fabsf(m*s), dr=fabsf(r*s);
    return make_float2((u-b)*inv+(dl<=dm?l:m)*(.5f*inv),
                       (c-u)*inv-(dm<=dr?m:r)*(.5f*inv));
}
__device__ float2 space(const float *p,int j,int n,int h,float inv,float s){
    float u=p[0],sg=(u>0)-(u<0);
    float b=j?p[-h]:u+sg*fabsf(u-p[h]);
    float c=j<n-1?p[h]:u+sg*fabsf(u-p[-h]);
    float a=j>=2?p[-2*h]:u+sg*(j?fabsf(u-b):2*fabsf(u-c));
    float d=j<n-2?p[2*h]:u+sg*(j<n-1?fabsf(u-c):2*fabsf(u-b));
    return eno(a,b,u,c,d,inv,s);
}
template<bool finish>
__global__ void advance(float* dst,const float* src,const float* initial,const float* base,
                         const float2* v,int n,int m,float dx,float dteta,float sx,float st,float dt){
    int i=blockIdx.x*blockDim.x+threadIdx.x;
    if(i>=n*n*m)return;
    int k=i%m, j=i/m;
    const float *p=src+i;
    float2 x=space(p,j/n,n,m*n,dx,sx), y=space(p,j%n,n,m,dx,sx);
    float2 t=eno(p[k<2?m-2:-2],p[k? -1:m-1],p[0],p[k<m-1?1:1-m],p[k<m-2?2:2-m],dteta,st);
    float2 w=v[k];
    float q=w.x*(.5f*(x.x+x.y))+fabsf(.5f*(t.x+t.y))+w.y*(.5f*(y.x+y.y));
    float diss=.5f*((x.y-x.x)*fabsf(w.x)+(t.y-t.x)+(y.y-y.x)*fabsf(w.y));
    float u=p[0]+dt*(q+diss);
    if(finish) u=fminf(initial[i],.5f*(base[i]+u));
    dst[i]=u;
}
#define CHECK(x) do{auto err=(x);if(err!=cudaSuccess){fprintf(stderr,"%d: %s\n",__LINE__,cudaGetErrorString(err));return -1;}}while(0)
extern "C" int run(float *host,float2 *vel,int n,int m){
    float *w,*tmp,*next,*term;
    float2 *v;
    int size=n*n*m*sizeof(float),grid=(n*n*m+255)/256;
    for(auto ptr:{&w,&tmp,&next,&term}){CHECK(cudaMalloc(ptr,size));}
    CHECK(cudaMalloc(&v,m*sizeof(float2)));
    CHECK(cudaMemcpy(v,vel,m*sizeof(float2),cudaMemcpyHostToDevice));
    CHECK(cudaMemcpy(term,host,size,cudaMemcpyHostToDevice));
    CHECK(cudaMemcpy(w,term,size,cudaMemcpyDeviceToDevice));
    double ix=(n-1)/12.,it=m/(2*M_PI);
    float step=.8f/(2*float(ix)+float(it));
    int count=0;
    for(double now=0;now<=2.-1e-4;){
        float dt=fmin(2.-now,double(step));
        advance<false><<<grid,256>>>(tmp,w,term,w,v,n,m,ix,it,.5*ix*ix,.5*it*it,dt);
        advance<true><<<grid,256>>>(next,tmp,term,w,v,n,m,ix,it,.5*ix*ix,.5*it*it,dt);
        CHECK(cudaGetLastError());
        std::swap(w,next); now+=dt; ++count;
    }
    CHECK(cudaMemcpy(host,w,size,cudaMemcpyDeviceToHost));
    for(auto ptr:{w,tmp,next,term}){CHECK(cudaFree(ptr));}
    CHECK(cudaFree(v));
    return count;
}
