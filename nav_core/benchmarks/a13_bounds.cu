// Paired outward-rounded Jacobi bounds. Build with --ftz=false --fmad=false.
// All states and coefficients are finite binary64. XY edges keep the terminal.
#include <cuda_runtime.h>
#include <cmath>
#include <utility>

#define TRY(call) do { cudaError_t e=(call); if(e!=cudaSuccess) return cudaGetErrorString(e); } while(0)
template<typename T> struct Mem {
    T *p=nullptr;
    ~Mem(){ if(p) cudaFree(p); }
    cudaError_t init(int n){ return cudaMalloc(&p,sizeof(T)*n); }
};
struct Grid {
    int nx,ny,nv,nt;
    double bt,bv;
    const double *cx,*cy,*plane;
};
struct Session {
    Grid g;
    int size,capacity;
    Mem<double> cx,cy,plane;
    Mem<double2> a,b,save,result;
    Mem<unsigned char> dirty,next;
    Mem<unsigned long long> count;
    Mem<int> indices;
    Mem<double> low,high;
};

extern "C" const char *create_bounds(Session **ps,int nx,int ny,int nv,int nt,double bt,double bv,
                                      double *cx,double *cy,int capacity) {
    Session &s=*(*ps=new Session{});
    int n=s.size=nx*ny*nv*nt, m=nv*nt;
    s.capacity=capacity;
    TRY(s.cx.init(m)); TRY(s.cy.init(m)); TRY(s.plane.init(nx*ny));
    TRY(cudaMemcpy(s.cx.p,cx,m*sizeof(double),cudaMemcpyHostToDevice));
    TRY(cudaMemcpy(s.cy.p,cy,m*sizeof(double),cudaMemcpyHostToDevice));
    s.g={nx,ny,nv,nt,bt,bv,s.cx.p,s.cy.p,s.plane.p};
    TRY(s.a.init(n)); TRY(s.b.init(n)); TRY(s.save.init(n));
    TRY(s.dirty.init(n)); TRY(s.next.init(n)); TRY(s.count.init(1));
    TRY(s.indices.init(capacity)); TRY(s.low.init(capacity)); TRY(s.high.init(capacity));
    TRY(s.result.init(capacity));
    return nullptr;
}
extern "C" void free_bounds(Session *s){ delete s; }

__global__ void seed(Grid g,int n,double2 *a,double2 *b,const double2 *prev,
                     double floor,double decrease,double increase) {
    int i=blockIdx.x*blockDim.x+threadIdx.x;
    if(i>=n) return;
    int cell=i/(g.nv*g.nt), x=cell/g.ny, y=cell%g.ny;
    double cap=g.plane[cell];
    double2 pair=make_double2(floor,cap);
    if(!x || !y || x==g.nx-1 || y==g.ny-1) pair.x=cap;
    else if(prev) {
        double2 old=prev[i];
        pair.x=fmax(floor,__dsub_rd(old.x,decrease));
        pair.y=fmin(cap,__dadd_ru(old.y,increase));
    }
    a[i]=b[i]=pair;
}
// source 0 cold, 1 current, 2 frozen (independent probes on the same revision).
extern "C" const char *seed_bounds(Session *s,const double *plane,int source,
                                    double floor,double decrease,double increase) {
    TRY(cudaMemcpy(s->plane.p,plane,sizeof(double)*s->g.nx*s->g.ny,cudaMemcpyHostToDevice));
    seed<<<(s->size+255)/256,256>>>(s->g,s->size,s->a.p,s->b.p,
            source==0?nullptr:(source==1?s->a.p:s->save.p),floor,decrease,increase);
    TRY(cudaGetLastError());
    return nullptr;
}
extern "C" const char *save_bounds(Session *s){
    TRY(cudaMemcpy(s->save.p,s->a.p,sizeof(double2)*s->size,cudaMemcpyDeviceToDevice));
    return nullptr;
}
extern "C" const char *read_bounds(Session *s,double2 *out){
    TRY(cudaMemcpy(out,s->a.p,sizeof(double2)*s->size,cudaMemcpyDeviceToHost));
    return nullptr;
}

__device__ inline double2 best(double2 a,double2 b) {
    return make_double2(fmax(a.x,b.x),fmax(a.y,b.y));
}
__device__ inline void add(double2 &q,double2 h,double2 z,double w) {
    q.x=__dadd_rd(q.x,__dmul_rd(w,__dsub_rd(z.x,h.x)));
    q.y=__dadd_ru(q.y,__dmul_ru(w,__dsub_ru(z.y,h.y)));
}
template<bool sparse,bool record>
__global__ void step(Grid g,int start,int width,int n,const double2 *src,double2 *dst,
                     const unsigned char *dirty,unsigned char *next,unsigned long long *count) {
    int k=blockIdx.x*blockDim.x+threadIdx.x;
    const int sy=g.nv*g.nt,sx=g.ny*sy;
    bool active=false;
    if(k<n) {
        int cell=start+(k/sy/width)*g.ny+k/sy%width;
        int j=k%sy,i=cell*sy+j,t=j%g.nt,v=j/g.nt;
        double cx=g.cx[j],cy=g.cy[j];
        int X=i+(cx<0?-sx:sx), Y=i+(cy<0?-sy:sy);
        int tm=t?i-1:i+g.nt-1,tp=t+1<g.nt?i+1:i-g.nt+1;
        int vm=v?i-g.nt:i,vp=v+1<g.nv?i+g.nt:i;
        active=!sparse || (dirty[i]|dirty[X]|dirty[Y]|dirty[tm]|dirty[tp]|dirty[vm]|dirty[vp]);
        bool mark=false;
        if(active) {
            double2 h=src[i],q=h,old=dst[i];
            add(q,h,src[X],fabs(cx)); add(q,h,src[Y],fabs(cy));
            add(q,h,best(src[tm],src[tp]),g.bt);
            if(g.nv>1) add(q,h,best(src[vm],src[vp]),g.bv);
            double cap=g.plane[cell];
            // Intersect with the previous enclosure, including outside a local box.
            q.x=fmax(h.x,fmin(q.x,cap)); q.y=fmin(h.y,fmin(q.y,cap));
            mark=__double_as_longlong(q.x)!=__double_as_longlong(old.x)
              || __double_as_longlong(q.y)!=__double_as_longlong(old.y);
            dst[i]=q;
        }
        next[i]=mark;
    }
    if(record) {
        unsigned bits=__ballot_sync(0xffffffff,active);
        if(bits && !(threadIdx.x&31)) atomicAdd(count,(unsigned long long)__popc(bits));
    }
}
// A new query or a box expansion always starts with two unrestricted sweeps
// inside the box. Unchanged exterior values are identical in both buffers.
extern "C" const char *advance_bounds(Session *s,int x,int y,int dx,int dy,int steps,
                                       int two,int reset,int record) {
    Grid g=s->g;
    if(x<1 || y<1 || dx<=0 || dy<=0 || x+dx>=g.nx || y+dy>=g.ny) return "bad box";
    int n=dx*dy*g.nt*g.nv;
    for(int j=0;j<steps;j++){
        bool sparse=two && j>=reset;
        #define SWEEP(S,R) step<S,R><<<(n+255)/256,256>>>(g,x*g.ny+y,dy,n,s->a.p,s->b.p,s->dirty.p,s->next.p,s->count.p)
        if(record){ if(sparse) SWEEP(true,true); else SWEEP(false,true); }
        else { if(sparse) SWEEP(true,false); else SWEEP(false,false); }
        #undef SWEEP
        TRY(cudaGetLastError());
        std::swap(s->a.p,s->b.p); std::swap(s->dirty.p,s->next.p);
    }
    return nullptr;
}

// Input coefficient intervals enclose b - gamma*a for the stored interpolation weights.
__global__ void slack(const double2 *a,int n,int stride,const int *ids,const double *l,
                      const double *h,double2 *result) {
    int row=blockIdx.x*blockDim.x+threadIdx.x;
    if(row>=n) return;
    double2 q=make_double2(0.,0.);
    for(int t=0;t<stride;t++){
        int k=row*stride+t;
        if(ids[k]<0) break;
        double2 w=a[ids[k]];
        if(!isfinite(w.x)||!isfinite(w.y)||w.x>w.y) { q=make_double2(NAN,NAN); break; }
        double low=fmin(__dmul_rd(l[k],w.x),__dmul_rd(l[k],w.y));
        double high=fmax(__dmul_ru(l[k],w.x),__dmul_ru(l[k],w.y));
        q.x=__dadd_rd(q.x,fmin(low,fmin(__dmul_rd(h[k],w.x),__dmul_rd(h[k],w.y))));
        q.y=__dadd_ru(q.y,fmax(high,fmax(__dmul_ru(h[k],w.x),__dmul_ru(h[k],w.y))));
    }
    result[row]=q;
}
extern "C" const char *load_actions(Session *s,int n,int stride,int *ids,double *l,double *h){
    if(n<=0 || stride<=0 || n>s->capacity/stride) return "bad action dimensions";
    int size=n*stride;
    TRY(cudaMemcpy(s->indices.p,ids,size*sizeof(int),cudaMemcpyHostToDevice));
    TRY(cudaMemcpy(s->low.p,l,size*sizeof(double),cudaMemcpyHostToDevice));
    TRY(cudaMemcpy(s->high.p,h,size*sizeof(double),cudaMemcpyHostToDevice));
    TRY(cudaMemset(s->count.p,0,sizeof(unsigned long long)));
    // Zero halos for sparse reads. Interior flags are rebuilt before using them.
    TRY(cudaMemset(s->dirty.p,0,s->size)); TRY(cudaMemset(s->next.p,0,s->size));
    return nullptr;
}
extern "C" const char *get_slack(Session *s,int n,int stride,double2 *out,unsigned long long *count){
    if(n<=0 || stride<=0 || n>s->capacity/stride) return "bad action dimensions";
    slack<<<(n+63)/64,64>>>(s->a.p,n,stride,s->indices.p,s->low.p,s->high.p,s->result.p);
    TRY(cudaGetLastError());
    TRY(cudaMemcpy(out,s->result.p,n*sizeof(double2),cudaMemcpyDeviceToHost));
    if(count) TRY(cudaMemcpy(count,s->count.p,sizeof(unsigned long long),cudaMemcpyDeviceToHost));
    return nullptr;
}
