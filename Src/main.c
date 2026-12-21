#include <tamtypes.h>
#include <kernel.h>
#include <sifrpc.h>
#include <stdio.h>
#include <math.h>
#include <graph.h>
#include <pad.h>

#define GRID 8
#define TILE 4.0f
#define LIMIT ((GRID * TILE) / 2.0f)

typedef struct { float x,y,z,u,v; u32 col; } Vtx;

static Vtx vtx[GRID*GRID];
static u16 idx[(GRID-1)*(GRID-1)*6];
static int pad_buf[2][256] __attribute__((aligned(64)));

// Estado jugador
static float px=0, py=3, pz=0, ry=0, rx=0, vy=0;
static int jumping=0, crouching=0;

static float noise(float x, float z){
    unsigned h=((int)(x*100)*374761393u+(int)(z*100)*668265263u)&0xFFFFFFFF;
    h=(h^(h>>13))*1274126177u; return ((float)((h>>16)&0xFFFF))/65535.0f;
}

static float height(float x, float z){
    return noise(x*0.3f,z*0.3f)*1.2f + noise(x*0.8f,z*0.8f)*0.4f;
}

static void init_terrain(){
    for(int j=0;j<GRID;j++) for(int i=0;i<GRID;i++){
        int k=j*GRID+i; float wx=(i-4)*TILE, wz=(j-4)*TILE;
        vtx[k].x=wx; vtx[k].y=height(wx,wz); vtx[k].z=wz;
        vtx[k].u=i; vtx[k].v=j;
        u8 g=100+(u8)(noise(wx,wz)*80), r=60+(u8)(noise(wx+50,wz)*40);
        vtx[k].col=r|(g<<8)|(40<<16)|(0x80<<24);
    }
    int t=0;
    for(int j=0;j<GRID-1;j++) for(int i=0;i<GRID-1;i++){
        int tl=j*GRID+i,tr=tl+1,bl=tl+GRID,br=bl+1;
        idx[t++]=tl;idx[t++]=bl;idx[t++]=tr;
        idx[t++]=tr;idx[t++]=bl;idx[t++]=br;
    }
}

static float ground_at(float x, float z){
    float gx=(x+LIMIT)/TILE, gz=(z+LIMIT)/TILE;
    int ix=gx, iz=gz; 
    if(ix<0)ix=0;if(ix>=GRID-1)ix=GRID-2;
    if(iz<0)iz=0;if(iz>=GRID-1)iz=GRID-2;
    float fx=gx-ix,fz=gz-iz;
    int a=iz*GRID+ix,b=a+1,c=a+GRID,d=c+1;
    float h0=vtx[a].y+(vtx[b].y-vtx[a].y)*fx;
    float h1=vtx[c].y+(vtx[d].y-vtx[c].y)*fx;
    return h0+(h1-h0)*fz;
}

int main(){
    SifInitRpc(0);
    graph_init();
    graph_set_mode(GRAPH_MODE_NTSC,640,448,GRAPH_MODE_FRAMEBUFFER);
    graph_set_bgcolor(0x40,0x60,0x80);
    pad_init(); pad_port_init(0,0);
    init_terrain();

    while(1){
        pad_port_read(0,0,pad_buf[0]);
        u32 btn=~pad_buf[0][0]; // 1=presionado
        float lx=((float)(pad_buf[0][2]-128))/128.0f;
        float ly=((float)(pad_buf[0][3]-128))/128.0f;
        float rx=((float)(pad_buf[0][4]-128))/128.0f;
        float ry_stk=((float)(pad_buf[0][5]-128))/128.0f;

        // Cámara
        ry-=rx*0.05f; rx+=ry_stk*0.03f;
        if(rx>1.2f)rx=1.2f; if(rx<-1.2f)rx=-1.2f;

        // Movimiento relativo a yaw
        float s=0.15f;
        px+=lx*s*cosf(ry)-ly*s*sinf(ry);
        pz+=lx*s*sinf(ry)+ly*s*cosf(ry);

        // Paredes invisibles
        float lim=LIMIT-0.5f;
        if(px<-lim)px=-lim; if(px>lim)px=lim;
        if(pz<-lim)pz=-lim; if(pz>lim)pz=lim;

        // Salto (Círculo)
        if((btn & PAD_CIRCLE) && !jumping){ vy=0.25f; jumping=1; }
        
        // Agacharse (Cuadrado)
        crouching=(btn & PAD_SQUARE)?1:0;

        // Gravedad y colisión
        vy-=0.012f; py+=vy;
        float gh=ground_at(px,pz);
        float ph=crouching?1.0f:1.8f;
        if(py<gh+ph){ py=gh+ph; vy=0; jumping=0; }

        // Render simple (triángulos coloreados)
        graph_wait_vsync();
        graph_clear();
        
        int total_tri=(GRID-1)*(GRID-1)*2;
        for(int t=0;t<total_tri;t++){
            int i0=idx[t*3],i1=idx[t*3+1],i2=idx[t*3+2];
            
            // Transformar a espacio cámara
            float v[3][3];
            for(int k=0;k<3;k++){
                int vi=k==0?i0:k==1?i1:i2;
                float dx=vtx[vi].x-px, dy=vtx[vi].y-py, dz=vtx[vi].z-pz;
                float cy=cosf(-ry),sy=sinf(-ry);
                float cx=cosf(-rx),sx=sinf(-rx);
                float x1=dx*cy-dz*sy, z1=dx*sy+dz*cy;
                float y1=dy*cx-z1*sx, z2=dy*sx+z1*cx;
                v[k][0]=x1; v[k][1]=y1; v[k][2]=z2;
            }
            
            // Culling detrás de cámara
            if(v[0][2]>0.1f&&v[1][2]>0.1f&&v[2][2]>0.1f) continue;
            
            // Proyección
            float fov=300.0f;
            int sx0=320+v[0][0]*fov/(v[0][2]+0.001f);
            int sy0=224-v[0][1]*fov/(v[0][2]+0.001f);
            int sx1=320+v[1][0]*fov/(v[1][2]+0.001f);
            int sy1=224-v[1][1]*fov/(v[1][2]+0.001f);
            int sx2=320+v[2][0]*fov/(v[2][2]+0.001f);
            int sy2=224-v[2][1]*fov/(v[2][2]+0.001f);
            
            // Fog simple
            float avg_z=(v[0][2]+v[1][2]+v[2][2])/3.0f;
            float fog=1.0f-(avg_z+30.0f)/60.0f;
            if(fog<0.2f)fog=0.2f; if(fog>1.0f)fog=1.0f;
            
            u32 col=vtx[i0].col;
            u8 r=(u8)(((col>>0)&0xFF)*fog);
            u8 g=(u8)(((col>>8)&0xFF)*fog);
            u8 b=(u8)(((col>>16)&0xFF)*fog);
            
            graph_draw_triangle(sx0,sy0,sx1,sy1,sx2,sy2,r|(g<<8)|(b<<16));
        }
        
        // HUD
        char buf[64];
        sprintf(buf,"POS:%.1f,%.1f,%.1f O=Saltar []=Agacharse",px,py,pz);
        graph_print_string(10,10,buf);
        graph_flip();
    }
    return 0;
}
