// Start field min(ell, U, previous field): call after seed and place_store.
#include "a14_budget.cu"

__global__ void lower(Grid<float> g, const float *old, float *start){
    int k=blockIdx.x*blockDim.x+threadIdx.x;
    if(k >= (g.nx-2)*(g.ny-2)) return;
    int i=blockIdx.y*g.nx*g.ny+(1+k/(g.ny-2))*g.ny+1+k%(g.ny-2);
    start[i]=fminf(start[i],old[i]);
}

extern "C" const char *lower_field(Base *dst, Base *src){
    auto d=dynamic_cast<Bench<float>*>(dst), p=dynamic_cast<Bench<float>*>(src);
    if(!d || !p || p==d || d->cells!=p->cells || d->states!=p->states) return "incompatible field buffers";
    lower<<<d->blocks,256,0,d->stream>>>(d->g,p->a,d->a);
    TRY(cudaGetLastError());
    TRY(cudaStreamSynchronize(d->stream));
    return nullptr;
}
// Offline tests only: any start field in the layout [v,theta,x,y]. Call after seed, with the XY boundary equal to ell.
extern "C" const char *write_field(Base *s, const float *in){
    auto d=dynamic_cast<Bench<float>*>(s);
    if(!d) return "FP32 required";
    TRY(cudaMemcpy(d->a,in,sizeof(float)*d->cells*d->states,cudaMemcpyHostToDevice));
    return nullptr;
}
