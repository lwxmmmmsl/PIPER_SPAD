// Headless rendering of actual ROS joint samples. No independent physics stepping.
#include <mujoco/mujoco.h>
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <cstdio>
#include <cstdlib>
#include <vector>
#include <iostream>
#include <fstream>
#include <string>
#include <cmath>
void render_warning(const char* message){std::fprintf(stderr,"MuJoCo warning: %s\n",message);}
int main(int argc,char** argv){
 mju_user_warning=render_warning;
 if(argc!=10){std::fprintf(stderr,"Expected model width height azimuth elevation distance lookat_x y z\n");return 2;}
 int width=std::atoi(argv[2]),height=std::atoi(argv[3]);
 bool capture=std::string(argv[4])=="capture";
 auto platform=(PFNEGLGETPLATFORMDISPLAYEXTPROC)eglGetProcAddress("eglGetPlatformDisplayEXT");
 EGLDisplay display=platform?platform(EGL_PLATFORM_SURFACELESS_MESA,EGL_DEFAULT_DISPLAY,nullptr):eglGetDisplay(EGL_DEFAULT_DISPLAY);
 if(display==EGL_NO_DISPLAY||!eglInitialize(display,nullptr,nullptr)){std::fprintf(stderr,"EGL initialization failed\n");return 3;}
 eglBindAPI(EGL_OPENGL_API);
 EGLint attrs[]={EGL_SURFACE_TYPE,EGL_PBUFFER_BIT,EGL_RENDERABLE_TYPE,EGL_OPENGL_BIT,EGL_RED_SIZE,8,EGL_GREEN_SIZE,8,EGL_BLUE_SIZE,8,EGL_DEPTH_SIZE,24,EGL_NONE};
 EGLConfig config;EGLint count;
 if(!eglChooseConfig(display,attrs,&config,1,&count)||count<1)return 4;
 EGLContext context=eglCreateContext(display,config,EGL_NO_CONTEXT,nullptr);
 EGLint surface_attrs[]={EGL_WIDTH,width,EGL_HEIGHT,height,EGL_NONE};
 EGLSurface surface=eglCreatePbufferSurface(display,config,surface_attrs);
 if(context==EGL_NO_CONTEXT||surface==EGL_NO_SURFACE||!eglMakeCurrent(display,surface,surface,context))return 5;
 char error[2048]={};mjModel* model=mj_loadXML(argv[1],nullptr,error,sizeof(error));
 if(!model){std::fprintf(stderr,"%s\n",error);return 6;}
 model->vis.global.offwidth=width;model->vis.global.offheight=height;
 mjData* data=mj_makeData(model);mjvScene scene;mjv_defaultScene(&scene);mjv_makeScene(model,&scene,3000);
 mjrContext render;mjr_defaultContext(&render);mjr_makeContext(model,&render,mjFONTSCALE_100);mjr_setBuffer(mjFB_OFFSCREEN,&render);
 if(render.currentBuffer!=mjFB_OFFSCREEN)return 7;
 mjvCamera camera;mjv_defaultCamera(&camera);camera.type=mjCAMERA_FREE;
 camera.azimuth=std::atof(argv[4]);camera.elevation=std::atof(argv[5]);camera.distance=std::atof(argv[6]);
 for(int j=0;j<3;j++)camera.lookat[j]=std::atof(argv[7+j]);
 if(capture){camera.type=mjCAMERA_FIXED;camera.fixedcamid=mj_name2id(model,mjOBJ_CAMERA,"rgbd");if(camera.fixedcamid<0)return 12;}
 mjvOption option;mjv_defaultOption(&option);option.geomgroup[3]=0;
 std::vector<unsigned char> rgb(width*height*3);std::vector<float> depth(width*height);
 int addresses[8];for(int j=0;j<8;j++){char name[20];std::sprintf(name,"joint%d",j+1);int id=mj_name2id(model,mjOBJ_JOINT,name);if(id<0)return 8;addresses[j]=model->jnt_qposadr[id];}
 double q[8];int frames=0;
 while(std::cin>>q[0]){
  for(int j=1;j<8;j++)if(!(std::cin>>q[j]))return 9;
  for(int j=0;j<8;j++)data->qpos[addresses[j]]=q[j];
  mj_forward(model,data);mjv_updateScene(model,data,&option,nullptr,&camera,mjCAT_ALL,&scene);
  mjrRect viewport={0,0,width,height};mjr_render(viewport,&scene,&render);render.readDepthMap=mjDEPTH_ZERONEAR;mjr_readPixels(rgb.data(),capture?depth.data():nullptr,viewport,&render);
  if(capture){
   std::string out=argv[5];std::ofstream color(out+"/rgb.raw",std::ios::binary),zfile(out+"/depth.raw",std::ios::binary),meta(out+"/native_camera.json");
   double near=model->vis.map.znear*model->stat.extent,far=model->vis.map.zfar*model->stat.extent;
   for(int row=height-1;row>=0;row--){color.write((char*)(rgb.data()+row*width*3),width*3);for(int x=0;x<width;x++){float v=depth[row*width+x];float z=v>=1?NAN:near*far/(far-(far-near)*v);zfile.write((char*)&z,sizeof(float));}}
   int id=camera.fixedcamid;double f=height/(2*std::tan(model->cam_fovy[id]*3.141592653589793/360));
   meta.precision(16);meta<<"{\"K\":[["<<f<<",0,"<<(width-1)/2.0<<"],[0,"<<f<<","<<(height-1)/2.0<<"],[0,0,1]],\"T_robot_base_camera_optical\":[";
   for(int r=0;r<3;r++){if(r)meta<<",";meta<<"[";for(int c=0;c<3;c++)meta<<data->cam_xmat[id*9+r*3+c]*(c==0?1:-1)<<",";meta<<data->cam_xpos[id*3+r]<<"]";}
   meta<<",[0,0,0,1]],\"near_m\":"<<near<<",\"far_m\":"<<far<<"}";
   frames++;break;
  }
  for(int row=height-1;row>=0;row--)if(std::fwrite(rgb.data()+row*width*3,1,width*3,stdout)!=(size_t)width*3)return 10;
  std::fflush(stdout);frames++;
 }
 std::fprintf(stderr,"Rendered %d frames with headless EGL\n",frames);
 mjr_freeContext(&render);mjv_freeScene(&scene);mj_deleteData(data);mj_deleteModel(model);
 eglMakeCurrent(display,EGL_NO_SURFACE,EGL_NO_SURFACE,EGL_NO_CONTEXT);eglDestroySurface(display,surface);eglDestroyContext(display,context);eglTerminate(display);
 return frames?0:11;
}
