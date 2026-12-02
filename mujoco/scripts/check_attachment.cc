#include <mujoco/mujoco.h>
#include <cstdio>
#include <cmath>
#include <algorithm>
#include <string>
int main(int argc,char**argv){
 if(argc!=2)return 2;char error[2048]={};auto*m=mj_loadXML(argv[1],nullptr,error,sizeof(error));if(!m){std::fprintf(stderr,"%s",error);return 3;}
 auto*d=mj_makeData(m);
 for(int k=7;k<=8;k++){char n[16];std::sprintf(n,"joint%d",k);int j=mj_name2id(m,mjOBJ_JOINT,n);d->qpos[m->jnt_qposadr[j]]=k==7?.035:-.035;}
 mj_forward(m,d);int site=mj_name2id(m,mjOBJ_SITE,"spad_mount_point");
 if(site<0)return 4;int finger=m->body_parentid[m->site_bodyid[site]];
 double center[3]={};bool found=false;for(int g=0;g<m->ngeom;g++)if(m->geom_bodyid[g]==finger && m->geom_type[g]==mjGEOM_BOX){for(int k=0;k<3;k++)center[k]=m->geom_pos[3*g+k];found=true;break;}
 if(!found)return 4;
 if(finger<0||site<0)return 4;
 double gap=0;for(int k=0;k<3;k++){double c=d->xpos[finger*3+k];for(int j=0;j<3;j++)c+=center[j]*d->xmat[finger*9+k*3+j];gap+=std::pow(c-d->site_xpos[site*3+k],2);}
 double lowest=1e9;
 for(int g=0;g<m->ngeom;g++){
  int b=m->geom_bodyid[g];const char*name=mj_id2name(m,mjOBJ_BODY,b);
  if(!name||(std::string(name)!="spad_body"&&std::string(name)!="spad_upper_jaw")||m->geom_type[g]!=mjGEOM_MESH)continue;
  int mesh=m->geom_dataid[g];for(int i=0;i<m->mesh_vertnum[mesh];i++){
   const float*v=m->mesh_vert+3*(m->mesh_vertadr[mesh]+i);double z=d->geom_xpos[3*g+2];for(int k=0;k<3;k++)z+=d->geom_xmat[9*g+6+k]*v[k];lowest=std::min(lowest,z);
  }
 }
 double height=d->site_xpos[site*3+2]-lowest;
 std::printf("{\"alignment_error_m\":%.12g,\"height_above_lowest_m\":%.12g}\n",std::sqrt(gap),height);
 mj_deleteData(d);mj_deleteModel(m);return std::sqrt(gap)<1e-8&&std::abs(height-.03)<1e-6?0:1;
}
