// Dense FP32/FP64 sweeps from an arbitrary initializer. Reuses the A1.4 sweep and node readback.
#include "a14_feedback.cu"

// Call after seed(plane): both buffers then hold ell on the fixed XY boundary.
extern "C" const char *load_field(Base *s,const void *field){
    if(auto p=dynamic_cast<Bench<float>*>(s)){
        TRY(cudaMemcpy(p->a,field,sizeof(float)*p->cells*p->states,cudaMemcpyHostToDevice));
        return nullptr;
    }
    if(auto p=dynamic_cast<Bench<double>*>(s)){
        TRY(cudaMemcpy(p->a,field,sizeof(double)*p->cells*p->states,cudaMemcpyHostToDevice));
        return nullptr;
    }
    return "unknown instance";
}
