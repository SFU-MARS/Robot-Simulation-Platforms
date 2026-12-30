// FP32 start field B0 = min(ell, U) on the GPU for the dense sweeps. Same lookup as fast_brt corner_numba._grid_min.
#include "a14_feedback.cu"

struct Table {
    int nx,ny,nv,nt;
    float lx,ly,hx,hy,rx,ry,reach,sa,drop,dx,dy;
};
constexpr int NT=30, CAP=128;
struct Face { float cx,cy,c,s,collapse,shift; int ti[NT]; float tw[NT]; };
struct Store {
    Table t;
    float *data=nullptr; Face *faces=nullptr; int *vi=nullptr; float *vw=nullptr;
    ~Store(){cudaFree(data);cudaFree(faces);cudaFree(vi);cudaFree(vw);}
};

// keep: lower the present field instead of starting from ell.
template<bool keep=false>
__global__ void place_faces(Grid<float> g,Table a,const float *table,const Face *faces,int count,
                            const int *vi,const float *vw,float *field){
    int k=blockIdx.x*blockDim.x+threadIdx.x;
    if(k>=(g.nx-2)*(g.ny-2)) return;
    int j=blockIdx.y, t=j%g.nt, v=j/g.nt, X=1+k/(g.ny-2), Y=1+k%(g.ny-2), xy=X*g.ny+Y;
    float best=keep?field[j*g.nx*g.ny+xy]:g.plane[xy];
    for(int n=0;n<count;n++){
        const Face &f=faces[n];
        float dx=X*a.dx-f.cx, dy=Y*a.dy-f.cy;       // centres are relative to the grid origin
        float x=f.c*dx+f.s*dy, y=-f.s*dx+f.c*dy;
        x=copysignf(fmaxf(fabsf(x)-f.collapse,0.f),x);
        if(fabsf(x)>a.rx || fabsf(y)>a.ry){
            best=fminf(best,fmaxf(fmaxf(fabsf(x)-a.reach,0.f),a.sa*fmaxf(fabsf(y)-a.reach,0.f))-f.shift);
            continue;
        }
        if(fmaxf(fabsf(x),a.sa*fabsf(y))-a.drop-f.shift>=best) continue;
        float fx=fminf(fmaxf((x-a.lx)/a.hx,0.f),a.nx-1.f), fy=fminf(fmaxf((y-a.ly)/a.hy,0.f),a.ny-1.f);
        int ix=min((int)fx,a.nx-2), iy=min((int)fy,a.ny-2);
        float wx=fx-ix, wy=fy-iy, wt=f.tw[t], val=0;
        int t0=f.ti[t], t1=t0+1<a.nt?t0+1:0;
        for(int c=0;c<4;c++){
            int u=c/2,b=c%2;
            float w=(u?wx:1-wx)*(b?wy:1-wy);
            const float *row=table+(((size_t)(ix+u)*a.ny+iy+b)*a.nv+vi[v])*a.nt;
            float z=(1-wt)*row[t0]+wt*row[t1];
            if(a.nv>1) z=(1-vw[v])*z+vw[v]*((1-wt)*row[a.nt+t0]+wt*row[a.nt+t1]);
            val+=w*z;
        }
        best=fminf(best,val-f.shift);
    }
    field[j*g.nx*g.ny+xy]=best;
}

extern "C" const char *open_store(Store **out,const Table *t,const float *data,int nv,const int *vi,const float *vw){
    auto p=*out=new Store(); p->t=*t;
    size_t n=(size_t)t->nx*t->ny*t->nv*t->nt;
    TRY(cudaMalloc(&p->data,n*sizeof(float))); TRY(cudaMalloc(&p->faces,CAP*sizeof(Face)));
    TRY(cudaMalloc(&p->vi,nv*sizeof(int))); TRY(cudaMalloc(&p->vw,nv*sizeof(float)));
    TRY(cudaMemcpy(p->data,data,n*sizeof(float),cudaMemcpyHostToDevice));
    TRY(cudaMemcpy(p->vi,vi,nv*sizeof(int),cudaMemcpyHostToDevice));
    TRY(cudaMemcpy(p->vw,vw,nv*sizeof(float),cudaMemcpyHostToDevice));
    return nullptr;
}
extern "C" void close_store(Store *p){delete p;}
template<bool keep>
const char *place_any(Base *s,Store *p,int count,const Face *faces){
    auto d=dynamic_cast<Bench<float>*>(s);
    if(!d || count<1 || count>CAP || d->g.nt!=NT) return "incompatible placement";
    TRY(cudaMemcpyAsync(p->faces,faces,count*sizeof(Face),cudaMemcpyHostToDevice,d->stream));
    place_faces<keep><<<d->blocks,256,0,d->stream>>>(d->g,p->t,p->data,p->faces,count,p->vi,p->vw,d->a);
    TRY(cudaGetLastError());
    TRY(cudaStreamSynchronize(d->stream));
    return nullptr;
}
// Call after seed(plane). Writes the interior of the current buffer; the fixed XY boundary stays ell.
extern "C" const char *place_store(Base *s,Store *p,int count,const Face *faces){return place_any<false>(s,p,count,faces);}
// The minimum with whatever the current buffer holds.
extern "C" const char *add_store(Base *s,Store *p,int count,const Face *faces){return place_any<true>(s,p,count,faces);}
