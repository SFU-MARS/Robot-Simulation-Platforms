// Resident single-segment SDF bank. XY and length coordinates are in index units.
#include "a14_starts.cu"

struct Segment {
    float x0,y0,c,s,heading,length;
};
struct Segments {Segment a[4];};
struct Library {
    int nx,ny,nv,nt,nl;
    float *data=nullptr;
};

extern "C" void release_bank(Library *b){if(b){cudaFree(b->data); delete b;}}
extern "C" const char *upload_bank(Library **out,int nx,int ny,int nv,int nt,int nl,const float *in){
    if(nx<2 || ny<2 || nv<1 || nt<2 || nl<2) return "invalid grid";
    auto b=*out=new Library{nx,ny,nv,nt,nl};
    size_t bytes=(size_t)nx*ny*nv*nt*nl*sizeof(float);
    TRY(cudaMalloc(&b->data,bytes));
    TRY(cudaMemcpy(b->data,in,bytes,cudaMemcpyHostToDevice));
    return nullptr;
}
__device__ float mix_value(float x,float y,float t){return x+t*(y-x);}
__device__ float interp_xy(const float *w,int ny,float fx,float fy){
    return mix_value(mix_value(w[0],w[1],fy),mix_value(w[ny],w[ny+1],fy),fx);
}

__global__ void capsule_min(Grid<float> g,Library b,Segments segments,int count,const float *old,float *out){
    int k=blockIdx.x*blockDim.x+threadIdx.x;
    if(k>=(g.nx-2)*(g.ny-2)) return;
    int x=1+k/(g.ny-2),y=1+k%(g.ny-2),xy=x*g.ny+y;
    int j=blockIdx.y,t=j%g.nt,v=j/g.nt,i=j*g.nx*g.ny+xy;
    float best=fminf(old[i],g.plane[xy]);
    int cells=b.nx*b.ny;
    for(int f=0;f<count;++f){
        Segment a=segments.a[f];
        float dx=x-a.x0,dy=y-a.y0;
        float X=a.c*dx+a.s*dy+(b.nx-1)*.5f,Y=-a.s*dx+a.c*dy+(b.ny-1)*.5f;
        if(X<0 || X>b.nx-1 || Y<0 || Y>b.ny-1) continue;
        int ix=min((int)X,b.nx-2),iy=min((int)Y,b.ny-2);
        float fx=X-ix,fy=Y-iy;
        int l=min((int)a.length,b.nl-2);
        float ft=a.heading-floorf(a.heading);
        int t0=(t+(int)floorf(a.heading))%b.nt,t1=(t0+1)%b.nt;
        float vals[2];
        #pragma unroll
        for(int z=0;z<2;++z){
            const float *row=b.data+((size_t)(l+z)*b.nv+v)*b.nt*cells+ix*b.ny+iy;
            vals[z]=mix_value(interp_xy(row+t0*cells,b.ny,fx,fy),interp_xy(row+t1*cells,b.ny,fx,fy),ft);
        }
        best=fminf(best,mix_value(vals[0],vals[1],a.length-l));
    }
    out[i]=best;
}

extern "C" const char *insert_capsules(Base *dst,Base *prev,Library *b,int count,const Segment *f){
    auto d=dynamic_cast<Bench<float>*>(dst),p=dynamic_cast<Bench<float>*>(prev);
    if(!p || !d || p==d || count<0 || count>4 || !b ||
       p->g.nx!=d->g.nx || p->g.ny!=d->g.ny || p->g.nt!=d->g.nt || p->g.nv!=d->g.nv ||
       b->nt!=d->g.nt || b->nv!=d->g.nv) return "incompatible fields";
    Segments seg{};
    for(int i=0;i<count;i++){
        if(!(f[i].length>=0 && f[i].length<=b->nl-1 && f[i].heading>=0 && f[i].heading<=b->nt))
            return "invalid segment";
        seg.a[i]=f[i];
    }
    capsule_min<<<d->blocks,256,0,d->stream>>>(d->g,*b,seg,count,p->a,d->a);
    TRY(cudaGetLastError());
    TRY(cudaStreamSynchronize(d->stream));
    return nullptr;
}
