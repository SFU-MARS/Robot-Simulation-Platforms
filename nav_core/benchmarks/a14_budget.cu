#pragma once
// Isolated streaming comparison. Both buffers have already received the new XY boundary.
#include "a14_cases.cu"

__global__ void cap_previous(Grid<float> g, const float *old, float *start){
    int k=blockIdx.x*blockDim.x+threadIdx.x;
    if(k >= (g.nx-2)*(g.ny-2)) return;
    int xy=(1+k/(g.ny-2))*g.ny+1+k%(g.ny-2);
    int i=blockIdx.y*g.nx*g.ny+xy;
    start[i]=fminf(old[i],g.plane[xy]);
}

extern "C" const char *reuse_field(Base *dst, Base *src){
    auto d=dynamic_cast<Bench<float>*>(dst);
    auto p=dynamic_cast<Bench<float>*>(src);
    if(!d || !p || p==d || d->g.nx!=p->g.nx || d->g.ny!=p->g.ny ||
       d->g.nv!=p->g.nv || d->g.nt!=p->g.nt) return "incompatible field buffers";
    // Source is published only after run() has synchronized its own stream.
    cap_previous<<<d->blocks,256,0,d->stream>>>(d->g,p->a,d->a);
    TRY(cudaGetLastError());
    TRY(cudaStreamSynchronize(d->stream));
    return nullptr;
}
