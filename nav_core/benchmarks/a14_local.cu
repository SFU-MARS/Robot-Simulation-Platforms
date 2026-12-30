// Experimental resident schedules. Reuse FP32 placement and fixed-grid buffers.
#include "a14_budget.cu"

struct Work {
    float *plane=nullptr,*tmp=nullptr,*minimum=nullptr;
    unsigned char *owner=nullptr,*last=nullptr,*next=nullptr;
    int tiles=0,size=0;
    ~Work(){
        cudaFree(plane); cudaFree(tmp); cudaFree(minimum);
        cudaFree(owner); cudaFree(last); cudaFree(next);
    }
};

extern "C" void free_work(Work *w){delete w;}
extern "C" const char *open_work(Work **out,Base *s){
    auto d=dynamic_cast<Bench<float>*>(s);
    if(!d) return "FP32 required";
    auto w=*out=new Work();
    w->size=d->cells*d->states;
    w->tiles=d->blocks.x*d->blocks.y;
    TRY(cudaMalloc(&w->plane,sizeof(float)*d->cells));
    TRY(cudaMalloc(&w->tmp,sizeof(float)*w->size));
    TRY(cudaMalloc(&w->minimum,sizeof(float)*w->size));
    TRY(cudaMalloc(&w->owner,w->size));
    TRY(cudaMalloc(&w->last,w->tiles)); TRY(cudaMalloc(&w->next,w->tiles));
    // 0x7f7f7f7f is finite and above every value in these fixtures.
    TRY(cudaMemset(w->plane,0x7f,sizeof(float)*d->cells));
    return nullptr;
}

__global__ void record_owner(Grid<float> g,int face,const float *tmp,float *best,unsigned char *owner){
    int k=blockIdx.x*256+threadIdx.x;
    if(k>=(g.nx-2)*(g.ny-2)) return;
    int i=blockIdx.y*g.nx*g.ny+(1+k/(g.ny-2))*g.ny+1+k%(g.ny-2);
    if(!face || tmp[i]<best[i]){
        owner[i]=(unsigned char)face;
        best[i]=tmp[i];
    }
}

// Re-evaluate individual lookups without the cap to recover the raw argmin.
// The store must still contain exactly the faces used in the just-completed placement.
extern "C" const char *owners(Base *s,Work *w,Store *store,int count){
    auto d=dynamic_cast<Bench<float>*>(s);
    if(!d || count<1 || count>CAP || w->size!=d->cells*d->states) return "bad owner request";
    auto g=d->g;
    g.plane=w->plane;
    // Use a sentinel on the boundary so all stencils touching it are included.
    TRY(cudaMemsetAsync(w->owner,255,w->size,d->stream));
    for(int i=0;i<count;i++){
        place_faces<<<d->blocks,256,0,d->stream>>>(g,store->t,store->data,store->faces+i,1,
                                                   store->vi,store->vw,w->tmp);
        record_owner<<<d->blocks,256,0,d->stream>>>(g,i,w->tmp,w->minimum,w->owner);
    }
    TRY(cudaGetLastError());
    TRY(cudaStreamSynchronize(d->stream));
    return nullptr;
}

template<bool first,bool restrict_switch>
__global__ void local_step(Grid<float> g,const float *a,float *b,const unsigned char *owner,
                           const unsigned char *last,unsigned char *next){
    int x=blockIdx.x, j=blockIdx.y, t=j%g.nt, v=j/g.nt, width=gridDim.x;
    int tm=j+(t?-1:g.nt-1),tp=j+(t+1<g.nt?1:1-g.nt);
    int vm=j-(v?g.nt:0),vp=j+(v+1<g.nv?g.nt:0);
    int tile=j*width+x;
    if(!first){
        // Each bit covers 256 consecutive interior XY points at one speed and heading.
        // A skipped tile did not change last step, so both ping-pong buffers already agree.
        int radius=(g.ny-2+255)/256;
        bool dirty=last[tm*width+x]||last[tp*width+x]||last[vm*width+x]||last[vp*width+x];
        for(int q=max(0,x-radius);q<=min(width-1,x+radius);q++) dirty|=last[j*width+q];
        if(!dirty){
            if(!threadIdx.x) next[tile]=0;
            return;
        }
    }
    int k=x*256+threadIdx.x;
    bool change=false;
    if(k<(g.nx-2)*(g.ny-2)){
        int xy=(1+k/(g.ny-2))*g.ny+1+k%(g.ny-2),cells=g.nx*g.ny,i=j*cells+xy;
        float cx=g.cx[j],cy=g.cy[j],h=a[i];
        int X=i+(cx<0?-g.ny:g.ny),Y=i+(cy<0?-1:1);
        int L=tm*cells+xy,R=tp*cells+xy,D=vm*cells+xy,U=vp*cells+xy;
        bool active=true;
        if(restrict_switch){
            int o=owner[i];
            active=(cx!=0 && owner[X]!=o)||(cy!=0 && owner[Y]!=o)||
                   (g.bt!=0 && (owner[L]!=o||owner[R]!=o))||
                   (g.bv!=0 && (owner[D]!=o||owner[U]!=o));
        }
        float q=h;
        if(active){
            q=h+abs(cx)*(a[X]-h)+abs(cy)*(a[Y]-h)+g.bt*(max(a[L],a[R])-h)+g.bv*(max(a[D],a[U])-h);
            q=g.plane[xy]<=q?g.plane[xy]:q;
        }
        b[i]=q;
        change=__float_as_uint(q)!=__float_as_uint(h);
    }
    int dirty=__syncthreads_or(change);
    if(!threadIdx.x) next[tile]=dirty;
}

extern "C" const char *local_run(Base *s,Work *w,int n,int use_switch){
    auto d=dynamic_cast<Bench<float>*>(s);
    if(!d || n<1 || w->size!=d->cells*d->states || w->tiles!=d->blocks.x*d->blocks.y)
        return "invalid local solve";
    for(int i=0;i<n;i++){
        if(i) local_step<false,false><<<d->blocks,256,0,d->stream>>>(d->g,d->a,d->b,w->owner,w->last,w->next);
        else if(use_switch) local_step<true,true><<<d->blocks,256,0,d->stream>>>(d->g,d->a,d->b,w->owner,w->last,w->next);
        else local_step<true,false><<<d->blocks,256,0,d->stream>>>(d->g,d->a,d->b,w->owner,w->last,w->next);
        std::swap(d->a,d->b);
        std::swap(w->last,w->next);
    }
    TRY(cudaGetLastError());
    TRY(cudaStreamSynchronize(d->stream));
    return nullptr;
}
extern "C" const char *read_owner(Work *w,unsigned char *out){
    TRY(cudaMemcpy(out,w->owner,w->size,cudaMemcpyDeviceToHost));
    return nullptr;
}
