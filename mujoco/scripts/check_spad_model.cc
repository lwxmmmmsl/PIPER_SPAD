// Compile against the existing native simulator's MuJoCo; no new Python environment.
#include <mujoco/mujoco.h>
#include <initializer_list>
#include <cstdio>
#include <cmath>
int main(int argc,char** argv){
 if(argc!=2)return 2;
 char error[2048]={};mjModel* m=mj_loadXML(argv[1],nullptr,error,sizeof(error));
 if(!m){std::fprintf(stderr,"%s\n",error);return 1;}
 mjData* d=mj_makeData(m);
 for(int test=0;test<3;test++){
  mj_resetData(m,d);
  double q[8]={0.1,0.5,-0.7,0.1,0.2,0.1,0.0175,-0.0175};
  if(test==1){q[6]=.035;q[7]=-.035;}if(test==2){q[6]=0;q[7]=0;}
  for(int j=0;j<8;j++){char n[20];std::sprintf(n,"joint%d",j+1);int id=mj_name2id(m,mjOBJ_JOINT,n);d->qpos[m->jnt_qposadr[id]]=q[j];}
  mj_forward(m,d);
  for(const char* name:{"link6","link7","spad_body","spad_measurement_tip"}){
   int id=mj_name2id(m,mjOBJ_BODY,name);if(id<0)return 3;
   std::printf("%d %s",test,name);
   for(int j=0;j<3;j++)std::printf(" %.12g",d->xpos[3*id+j]);
   for(int j=0;j<9;j++)std::printf(" %.12g",d->xmat[9*id+j]);std::puts("");
  }
 }
 mj_deleteData(d);mj_deleteModel(m);return 0;
}
