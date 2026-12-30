// Isolated dense terminal-start benchmark. No production solver or controller calls.
// Layout [v,theta,x,y]. Compile with --fmad=false --ftz=false.
#include <cuda_runtime.h>
#include <algorithm>
#include <cmath>
#include <utility>

#define TRY(call) do { cudaError_t err=(call); if (err!=cudaSuccess) return cudaGetErrorString(err); } while(0)
constexpr int BATCH=32;
template<class T> struct Grid {
    int nx,ny,nv,nt;
    T bt,bv;
    const T *cx,*cy,*plane;
};

template<class T,bool measure>
__global__ void sweep(Grid<T> g,const T* a,T* b,unsigned long long* delta) {
    int k=blockIdx.x*blockDim.x+threadIdx.x;
    int j=blockIdx.y, t=j%g.nt, v=j/g.nt;
    int cells=g.nx*g.ny;
    T diff=0;
    if (k<(g.nx-2)*(g.ny-2)) {
        int xy=(1+k/(g.ny-2))*g.ny+1+k%(g.ny-2);
        int i=j*cells+xy;
        T cx=g.cx[j], cy=g.cy[j], h=a[i];
        T X=a[i+(cx<0?-g.ny:g.ny)], Y=a[i+(cy<0?-1:1)];
        T tm=a[i+(t?-1:g.nt-1)*cells], tp=a[i+(t+1<g.nt?1:1-g.nt)*cells];
        T vm=a[i-(v?g.nt:0)*cells], vp=a[i+(v+1<g.nv?g.nt:0)*cells];
        T q=h+abs(cx)*(X-h)+abs(cy)*(Y-h)+g.bt*(max(tm,tp)-h)+g.bv*(max(vm,vp)-h);
        q=g.plane[xy]<=q?g.plane[xy]:q;
        b[i]=q;
        diff=abs(q-h);
    }
    if (measure) {
        for(int d=16;d;d>>=1) diff=max(diff,__shfl_down_sync(0xffffffff,diff,d));
        if (!(threadIdx.x&31) && diff>0)
            atomicMax(delta,(unsigned long long)__double_as_longlong((double)diff));
    }
}

template<class T>
__global__ void reset(Grid<T> g,T* a,T* b){
    int xy=blockIdx.x*blockDim.x+threadIdx.x;
    if(xy<g.nx*g.ny) {
        int i=blockIdx.y*g.nx*g.ny+xy;
        a[i]=b[i]=g.plane[xy];
    }
}

struct Base {
    cudaStream_t stream=nullptr;
    cudaGraphExec_t graph=nullptr;
    unsigned long long *stats=nullptr;
    double *host=nullptr;
    virtual const char *run(int n,int mode,double *trace)=0;
    virtual const char *seed(const void *plane)=0;
    virtual const char *read(void *out)=0;
    virtual ~Base(){
        if(graph) cudaGraphExecDestroy(graph);
        if(stream) cudaStreamDestroy(stream);
        cudaFree(stats); cudaFreeHost(host);
    }
};

template<class T> struct Bench : Base {
    T *first=nullptr,*a=nullptr,*b=nullptr,*plane=nullptr,*cx=nullptr,*cy=nullptr;
    Grid<T> g{};
    dim3 blocks;
    int cells, states;
    ~Bench(){cudaFree(a);cudaFree(b);cudaFree(plane);cudaFree(cx);cudaFree(cy);}
    void enqueue(int n,bool measure) {
        if(measure) cudaMemsetAsync(stats,0,n*sizeof(double),stream);
        for(int i=0;i<n;i++) {
            if(measure) sweep<T,true><<<blocks,256,0,stream>>>(g,a,b,stats+i);
            else sweep<T,false><<<blocks,256,0,stream>>>(g,a,b,nullptr);
            std::swap(a,b);
        }
    }
    const char *init(int x,int y,int v,int t,double bt,double bv,const void *X,const void *Y){
        cells=x*y; states=v*t;
        blocks=dim3(((x-2)*(y-2)+255)/256,states);
        TRY(cudaStreamCreateWithFlags(&stream,cudaStreamNonBlocking));
        TRY(cudaMalloc(&a,sizeof(T)*cells*states));
        TRY(cudaMalloc(&b,sizeof(T)*cells*states));
        first=a;
        TRY(cudaMalloc(&plane,sizeof(T)*cells));
        TRY(cudaMalloc(&cx,sizeof(T)*states)); TRY(cudaMalloc(&cy,sizeof(T)*states));
        TRY(cudaMalloc(&stats,BATCH*sizeof(double))); TRY(cudaMallocHost(&host,BATCH*sizeof(double)));
        TRY(cudaMemcpy(cx,X,states*sizeof(T),cudaMemcpyHostToDevice));
        TRY(cudaMemcpy(cy,Y,states*sizeof(T),cudaMemcpyHostToDevice));
        TRY(cudaDeviceSynchronize());
        g={x,y,v,t,T(bt),T(bv),cx,cy,plane};
        cudaGraph_t capture;
        TRY(cudaStreamBeginCapture(stream,cudaStreamCaptureModeThreadLocal));
        enqueue(BATCH,true);
        TRY(cudaStreamEndCapture(stream,&capture));
        TRY(cudaGraphInstantiate(&graph,capture,nullptr,nullptr,0));
        TRY(cudaGraphDestroy(capture));
        return nullptr;
    }
    const char *seed(const void *p) override{
        if(a!=first) std::swap(a,b);
        TRY(cudaMemcpyAsync(plane,p,cells*sizeof(T),cudaMemcpyHostToDevice,stream));
        reset<<<dim3((cells+255)/256,states),256,0,stream>>>(g,a,b);
        TRY(cudaStreamSynchronize(stream));
        return nullptr;
    }
    // 0: every sweep, 1: direct launch batch, 2: graph batch, 3: no statistics,
    // 4: same stats/launches as mode 1 with a synchronous read after each sweep.
    const char *run(int n,int mode,double *trace) override{
        while(n>0){
            int count=mode==0?1:std::min(BATCH,n);
            if(mode==2 && count==BATCH) {
                if(a!=first) return "graph requires even step offset";
                // Graph is captured on the original buffer pair. Only run after
                // reset to the same orientation (even number of preceding steps).
                TRY(cudaGraphLaunch(graph,stream));
            } else if(mode==4) {
                TRY(cudaMemsetAsync(stats,0,count*sizeof(double),stream));
                for(int j=0;j<count;j++){
                    sweep<T,true><<<blocks,256,0,stream>>>(g,a,b,stats+j);
                    std::swap(a,b);
                    TRY(cudaMemcpyAsync(host+j,stats+j,sizeof(double),cudaMemcpyDeviceToHost,stream));
                    TRY(cudaStreamSynchronize(stream));
                }
            } else enqueue(count,mode!=3);
            TRY(cudaGetLastError());
            if(mode!=3){
                if(mode!=4){
                    TRY(cudaMemcpyAsync(host,stats,count*sizeof(double),cudaMemcpyDeviceToHost,stream));
                    TRY(cudaStreamSynchronize(stream));
                }
                std::copy_n(host,count,trace); trace+=count;
            }
            n-=count;
        }
        TRY(cudaStreamSynchronize(stream));
        return nullptr;
    }
    const char *read(void *out) override{
        TRY(cudaMemcpy(out,a,sizeof(T)*cells*states,cudaMemcpyDeviceToHost));
        return nullptr;
    }
};

extern "C" const char *create(Base **s,int bits,int x,int y,int v,int t,double bt,double bv,const void *X,const void *Y){
    if(bits==64){
        auto p=new Bench<double>(); *s=p;
        return p->init(x,y,v,t,bt,bv,X,Y);
    }
    auto p=new Bench<float>(); *s=p;
    return p->init(x,y,v,t,bt,bv,X,Y);
}
extern "C" const char *seed(Base *s,const void *p){return s->seed(p);}
extern "C" const char *run(Base *s,int n,int mode,double *trace){return s->run(n,mode,trace);}
extern "C" const char *read_field(Base *s,void *out){return s->read(out);}
extern "C" void destroy(Base *s){delete s;}
