// Extend the isolated sweep benchmark with a small readback for one decision.
#include "a14_sweep.cu"

template<class T>
__global__ void gather(Grid<T> g, const T *a, const int *indices, T *out, int count){
    int i=blockIdx.x*blockDim.x+threadIdx.x;
    if(i<count){
        int k=indices[i], j=k%(g.nt*g.nv);
        out[i]=a[j*g.nx*g.ny+k/(g.nt*g.nv)];
    }
}

template<class T> struct Query : Bench<T> {
    int *ids=nullptr;
    T *values=nullptr;
    static constexpr int capacity=2048;
    ~Query(){cudaFree(ids);cudaFree(values);}
    const char *get(int n,const int *indices,T *out){
        if(n<1 || n>capacity) return "invalid query size";
        if(!ids){
            TRY(cudaMalloc(&ids,sizeof(int)*capacity));
            TRY(cudaMalloc(&values,sizeof(T)*capacity));
        }
        TRY(cudaMemcpyAsync(ids,indices,sizeof(int)*n,cudaMemcpyHostToDevice,this->stream));
        gather<<<(n+127)/128,128,0,this->stream>>>(this->g,this->a,ids,values,n);
        TRY(cudaGetLastError());
        TRY(cudaMemcpyAsync(out,values,sizeof(T)*n,cudaMemcpyDeviceToHost,this->stream));
        TRY(cudaStreamSynchronize(this->stream));
        return nullptr;
    }
};

extern "C" const char *read_nodes(Base *s,int n,const int *ids,void *values){
    if(auto p=dynamic_cast<Query<double>*>(s)) return p->get(n,ids,(double*)values);
    if(auto p=dynamic_cast<Query<float>*>(s)) return p->get(n,ids,(float*)values);
    return "not a query instance";
}
extern "C" const char *query_create(Base **s,int bits,int x,int y,int v,int t,double bt,double bv,const void *X,const void *Y){
    if(bits==64){
        auto p=new Query<double>(); *s=p;
        return p->init(x,y,v,t,bt,bv,X,Y);
    }
    auto p=new Query<float>(); *s=p;
    return p->init(x,y,v,t,bt,bv,X,Y);
}
