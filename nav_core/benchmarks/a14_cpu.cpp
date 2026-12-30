// One decision on the CPU: start field, capsule placement and FP32 sweeps on a window that shrinks with the time left.
// Same stencil as a14_sweep.cu and same lookup as a14_cases.cu. Layout [v][theta][x][y].
// g++ -O3 -mavx2 -mfma -ffp-contract=off -fno-math-errno -fno-trapping-math -fopenmp -shared -fPIC a14_cpu.cpp -o cpu.so
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <omp.h>
#include <vector>

struct Op { int nx,ny,nv,nt; float bt,bv,dx,dy; const float *cx,*cy; };
struct Tab { int nx,ny; float lx,ly,hx,hy; const float *data; };                 // [v][theta][x][y], speeds of the grid
struct Face { float cx,cy,c,s,shift; int table; int ti[30]; float tw[30]; };
struct Box { int x0,x1,y0,y1,t0,t1,v0,v1; };                                     // half open; t0 may be negative, periodic

static float *buf[2]; static size_t room;
static double now(){ return 1e3*std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

// plane, old: whole grid. box[0..n-1]: cells of each sweep. ids: nodes [x][y][v][theta] to read. ms: start, placement, sweeps.
extern "C" int solve(const Op *g,const float *plane,const float *old,int nf,const Face *faces,const Tab *tabs,
                     int n,const Box *box,int nq,const int *ids,float *out,double *ms,int threads){
    const Box w=box[0];
    const int X0=w.x0-1, Y0=w.y0-1, wx=w.x1-w.x0+2, wy=(w.y1-w.y0+2+7)/8*8, nt=g->nt, nv=g->nv;
    const size_t cells=(size_t)wx*wy, need=cells*nt*nv;
    if(X0<0 || Y0<0 || w.x1+1>g->nx || w.y1+1>g->ny) return 1;
    if(need>room){
        for(auto &b:buf){ free(b); b=(float*)aligned_alloc(64,(need*4+63)/64*64); }
        room=need;
        #pragma omp parallel for num_threads(threads) schedule(static)
        for(size_t i=0;i<need;i+=1024) buf[0][i]=buf[1][i]=0;
    }
    float *A=buf[0], *B=buf[1];
    // slices that some sweep reads
    std::vector<char> use(nv*nt,0);
    for(int v=std::max(0,w.v0-1);v<std::min(nv,w.v1+1);v++) for(int t=w.t0-1;t<=w.t1;t++) use[v*nt+((t%nt)+nt)%nt]=1;
    std::vector<int> S; for(int j=0;j<nv*nt;j++) if(use[j]) S.push_back(j);
    double T[4]; T[0]=now();
    const int copyw=std::min(wy,g->ny-Y0);
    #pragma omp parallel num_threads(threads)
    {
        #pragma omp for schedule(static)
        for(int q=0;q<(int)S.size();q++){
            const int j=S[q];
            float *a=A+j*cells;
            for(int x=0;x<wx;x++){
                const size_t o=(size_t)(X0+x)*g->ny+Y0;
                const float *p=plane+o, *r=old?old+(size_t)j*g->nx*g->ny+o:nullptr;
                float *d=a+(size_t)x*wy;
                if(r && X0+x>0 && X0+x<g->nx-1){
                    #pragma omp simd
                    for(int y=0;y<copyw;y++) d[y]=std::min(p[y],r[y]);
                    if(Y0==0) d[0]=p[0];
                    if(Y0+copyw==g->ny) d[copyw-1]=p[copyw-1];
                } else memcpy(d,p,copyw*4);
                for(int y=copyw;y<wy;y++) d[y]=1e6f;
            }
        }
        #pragma omp single
        T[1]=now();
        if(nf){
            std::vector<float> blend;
            #pragma omp for schedule(dynamic)
            for(int q=0;q<(int)S.size();q++){
                const int j=S[q], v=j/nt, t=j%nt;
                float *a=A+j*cells;
                for(int f=0;f<nf;f++){
                    const Face &F=faces[f]; const Tab &U=tabs[F.table];
                    const size_t m=(size_t)U.nx*U.ny;
                    const int t0=F.ti[t], t1=t0+1<nt?t0+1:0;
                    const float *r0=U.data+(size_t)(v*nt+t0)*m, *r1=U.data+(size_t)(v*nt+t1)*m;
                    if(blend.size()<m) blend.resize(m);
                    float *z=blend.data(); const float wt=F.tw[t], sh=F.shift;
                    #pragma omp simd
                    for(size_t i=0;i<m;i++) z[i]=(1-wt)*r0[i]+wt*r1[i];
                    const float rx=-U.lx, ry=-U.ly, ihx=1/U.hx, ihy=1/U.hy, mx=U.nx-1.f, my=U.ny-1.f;
                    const int nx2=U.nx-2, ny2=U.ny-2, uy=U.ny;
                    // cells inside the bounding circle of the table
                    const float rad=std::sqrt(rx*rx+ry*ry);
                    const int xa=std::max(1,std::max((int)std::floor((F.cx-rad)/g->dx),0)+1-X0-1), xb=std::min(wx-1,(int)std::ceil((F.cx+rad)/g->dx)+1-X0);
                    for(int x=std::max(xa,0);x<xb;x++){
                        if(X0+x<1 || X0+x>g->nx-2) continue;
                        float *d=a+(size_t)x*wy;
                        const float ex=(X0+x)*g->dx-F.cx;
                        const int ya=std::max(1-Y0,std::max(0,(int)std::floor((F.cy-rad)/g->dy)-Y0)), yb=std::min(std::min(wy,g->ny-1-Y0),(int)std::ceil((F.cy+rad)/g->dy)+1-Y0);
                        #pragma omp simd
                        for(int y=ya;y<yb;y++){
                            const float ey=(Y0+y)*g->dy-F.cy;
                            const float px=F.c*ex+F.s*ey, py=-F.s*ex+F.c*ey;
                            const float fx=std::min(std::max((px-U.lx)*ihx,0.f),mx), fy=std::min(std::max((py-U.ly)*ihy,0.f),my);
                            const int ix=std::min((int)fx,nx2), iy=std::min((int)fy,ny2);
                            const float ax=fx-ix, ay=fy-iy;
                            const int o=ix*uy+iy;
                            const float val=(1-ax)*((1-ay)*z[o]+ay*z[o+1])+ax*((1-ay)*z[o+uy]+ay*z[o+uy+1])-sh;
                            const float in=(std::fabs(px)<=rx && std::fabs(py)<=ry)?val:1e6f;
                            d[y]=std::min(d[y],in);
                        }
                    }
                }
            }
        }
        #pragma omp for schedule(static)
        for(int q=0;q<(int)S.size();q++) memcpy(B+S[q]*cells,A+S[q]*cells,cells*4);
        #pragma omp single
        T[2]=now();
        for(int k=0;k<n;k++){
            const Box b=box[k];
            const float *a=k%2?B:A; float *d=k%2?A:B;
            const int nth=b.t1-b.t0, all=(b.v1-b.v0)*nth;
            #pragma omp for schedule(static)
            for(int q=0;q<all;q++){
                const int v=b.v0+q/nth, t=(((b.t0+q%nth)%nt)+nt)%nt, j=v*nt+t;
                const float cx=g->cx[j], cy=g->cy[j], ax=std::fabs(cx), ay=std::fabs(cy), bt=g->bt, bv=g->bv;
                const float *h=a+j*cells, *tm=a+(v*nt+(t?t-1:nt-1))*cells, *tp=a+(v*nt+(t+1<nt?t+1:0))*cells;
                const float *vm=v?h-nt*cells:h, *vp=v+1<nv?h+nt*cells:h;
                float *o=d+j*cells;
                const ptrdiff_t ox=cx<0?-wy:wy, oy=cy<0?-1:1;
                for(int x=b.x0-X0;x<b.x1-X0;x++){
                    const ptrdiff_t r=(ptrdiff_t)x*wy;
                    const float *H=h+r,*HX=h+r+ox,*HY=h+r+oy,*L=tm+r,*R=tp+r,*D=vm+r,*U=vp+r,*P=plane+(size_t)(X0+x)*g->ny+Y0;
                    float *O=o+r;
                    #pragma omp simd
                    for(int y=b.y0-Y0;y<b.y1-Y0;y++){
                        const float c=H[y];
                        const float z=c+ax*(HX[y]-c)+ay*(HY[y]-c)+bt*(std::max(L[y],R[y])-c)+bv*(std::max(D[y],U[y])-c);
                        O[y]=P[y]<=z?P[y]:z;
                    }
                }
            }
        }
    }
    T[3]=now();
    const float *a=n%2?B:A;
    for(int i=0;i<nq;i++){
        const int j=ids[i]%(nv*nt), xy=ids[i]/(nv*nt), x=xy/g->ny-X0, y=xy%g->ny-Y0;
        out[i]=(x<0||y<0||x>=wx||y>=wy||!use[j])?NAN:a[j*cells+(size_t)x*wy+y];
    }
    for(int i=0;i<3;i++) ms[i]=T[i+1]-T[i];
    return 0;
}
