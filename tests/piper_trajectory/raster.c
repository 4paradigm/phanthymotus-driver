/* CPU-only orthographic z-buffer for the left 640 x 548 viewport. */
#include <math.h>
#include <stdint.h>
#define W 640
#define H 548

void draw(uint8_t *pixels, const double *pose, const double *vertices,
          const int *faces, int vertex_count, int face_count) {
    static float depth[W*H];
    if (vertex_count < 1 || vertex_count > 20000) return;
    double v[vertex_count][3];
    for(int i=0;i<W*H;i++) depth[i]=-1e8f;
    for(int i=0;i<vertex_count;i++){
        const double *p=vertices+4*i;
        int link=(int)p[0];
        if(link<0 || link>13) return;
        const double *m=pose+12*link;
        for(int j=0;j<3;j++)
            v[i][j]=m[j]+p[1]*m[j+3]+p[2]*m[j+6]+p[3]*m[j+9];
    }
    for(int f=0;f<face_count;f++){
        const int *t=faces+4*f;
        if((unsigned)t[0]>=vertex_count || (unsigned)t[1]>=vertex_count ||
           (unsigned)t[2]>=vertex_count) continue;
        double *a=v[t[0]],*b=v[t[1]],*c=v[t[2]];
        double ux=b[0]-a[0],uy=b[1]-a[1],uz=b[2]-a[2];
        double vx=c[0]-a[0],vy=c[1]-a[1],vz=c[2]-a[2];
        double nx=uy*vz-uz*vy,ny=uz*vx-ux*vz,nz=ux*vy-uy*vx;
        if(nz>=-1e-8) continue;
        double l=.56+.55*fmax(0,(nx*.32+ny*.66-nz*.68)/sqrt(nx*nx+ny*ny+nz*nz));
        static const int palette[4][3]={{79,112,151},{162,195,234},{142,91,63},{230,170,108}};
        const int *rgb=palette[t[3]&3];
        int r=rgb[0]*l,g=rgb[1]*l,bl=rgb[2]*l;
        int xmin=fmax(0,fmin(a[0],fmin(b[0],c[0]))),xmax=fmin(W-1,fmax(a[0],fmax(b[0],c[0])));
        int ymin=fmax(0,fmin(a[1],fmin(b[1],c[1]))),ymax=fmin(H-1,fmax(a[1],fmax(b[1],c[1])));
        for(int y=ymin;y<=ymax;y++) for(int x=xmin;x<=xmax;x++){
            double dx=x+.5-a[0],dy=y+.5-a[1];
            double u=dx*vy-dy*vx,w=dy*ux-dx*uy;
            if(u>0 || w>0 || u+w<nz) continue;
            double z=a[2]+(u*uz+w*vz)/nz;
            int i=y*W+x;
            if(z<=depth[i]) continue;
            depth[i]=z;
            pixels[3*i]=r; pixels[3*i+1]=g; pixels[3*i+2]=bl>255?255:bl;
        }
    }
}
