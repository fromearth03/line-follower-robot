/* Wobble simulation, compiled against any version of robot_logic6.h:
 *   gcc -O2 -I. -o sim sim_wobble.c -lm            (current)
 *   gcc -O2 -Iknown_good/v6.1 ...                  (older version)
 * Sensor levels, noise and flags come from the recorded run. Geometry and motor
 * response are ASSUMED; the sweep covers a range of them. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include LOGIC
#ifndef NOISE
#define NOISE 60
#endif
static double rnd(void){return rand()/(double)RAND_MAX*2-1;}
typedef struct {double cen,swing,worst,turns;int stops;} res_t;
static res_t sim(double R,int dir,double half,double blur,double lead,double lag,double kv,double gr,double noise){
    ctl_t c; memset(&c,0,sizeof c); int16_t l=0,r=0; uint16_t now=0; uint8_t fl=0,fr=0; res_t q={0};
    double x=0,y=0.4,h=0,vl=0,vr=0,nL=0,nR=0; int n=0,cen=0,last=0; double hs=0;
    for(int i=0;i<6000;++i,now+=5){
        int raw[2];
        nL+=(noise*rnd()-nL)*0.6; nR+=(noise*rnd()-nR)*0.6;
        for(int k=0;k<2;++k){double side=k?-1.25:1.25,sx=x+lead*cos(h)-side*sin(h),sy=y+lead*sin(h)+side*cos(h);
            double d=R?fabs(hypot(sx,sy-dir*R)-R):fabs(sy);
            raw[k]=(int)(42+838/(1+exp((d-half)/blur))+(k?nR:nL)); if(raw[k]<0)raw[k]=0;}
        if(l||r)for(int k=0;k<2;++k){raw[k]=(int)(raw[k]*0.885);
#ifdef MOTOR_COMP_PCT
            raw[k]=sensor_comp((int16_t)raw[k],1);
#endif
        }
        fl=sees_black(fl,raw[0]); fr=sees_black(fr,raw[1]);
        q.stops+=ctl_step(&c,1,fl,fr,normalise(raw[0]),normalise(raw[1]),now,&l,&r);
        double tl=l>50?(l-50)*kv:0,tr=r>50?(r-50)*kv*gr:0;
        if(getenv("STIFF")) tr=(r>(vr<1?125:95))?(r-95)*kv*1.55*gr/0.77:0;   /* stiff right wheel */
        vl+=(tl-vl)*5/lag; vr+=(tr-vr)*5/lag;
        double w=(vr-vl)/13; h+=w*0.005; x+=(vl+vr)/2*cos(h)*0.005; y+=(vl+vr)/2*sin(h)*0.005;
        if(i<400)continue;
        ++n; cen+=fl&&fr; double wc=R?dir*(vl+vr)/2/R:0; hs+=(w-wc)*(w-wc);
        int p=(l==0&&r>0)?1:(r==0&&l>0)?-1:0; if(p&&p!=last){q.turns++;last=p;}
        double d=R?fabs(hypot(x,y-dir*R)-R):fabs(y); if(d>q.worst)q.worst=d;
    }
    q.cen=100.0*cen/n;q.swing=sqrt(hs/n)*57.3;q.turns/=28;return q;
}
int main(int argc,char**argv){
    if(argc>1&&!strcmp(argv[1],"fit")){
        for(double half=1.35;half<2.3;half+=0.15)for(double blur=0.15;blur<0.5;blur+=0.1){
            res_t q=sim(0,1,half,blur,8,80,0.6,0.77,60);
            printf("half %.2f blur %.2f  both black %3.0f%%  hard turns/s %.1f  swing %3.0f deg/s worst %.1f stops %d\n",half,blur,q.cen,q.turns,q.swing,q.worst,q.stops);}
        return 0;}
    double H[]={1.5,1.8,2.2},B[]={0.15,0.3},L[]={5,8,11},G[]={60,120},K[]={0.4,0.6,0.8},T[]={0.68,0.77,0.88};
    double RR[]={0,40,20}; const char*nm[]={"straight","curve R40","curve R20"};
    for(int k=0;k<3;++k){double cen=0,sw=0,tu=0,wo=0;int n=0,bad=0;
        for(int a=0;a<3;a++)for(int b=0;b<2;b++)for(int e=0;e<3;e++)for(int g=0;g<2;g++)for(int f=0;f<3;f++)for(int t=0;t<3;t++)for(int d=-1;d<2;d+=2){
            if(!RR[k]&&d<0)continue;
            res_t q=sim(RR[k],d,H[a],B[b],L[e],G[g],K[f],T[t],NOISE);++n;cen+=q.cen;sw+=q.swing;tu+=q.turns;if(q.worst>wo&&q.worst<9)wo=q.worst;bad+=q.stops||q.worst>9;}
        printf("%-10s lost %3d/%d  both black %3.0f%%  hard turns/s %.2f  swing %3.0f deg/s\n",nm[k],bad,n,cen/n,tu/n,sw/n);}
}
