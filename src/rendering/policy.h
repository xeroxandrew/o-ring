#pragma once

#include <mujoco/mujoco.h>
#include <GL/osmesa.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace oring::policy {
class Cameras {
 public:
  static constexpr int width=640,height=360;
  // Top-down HWC RGB, overhead then left and right wrists. The fourth
  // panel and all annotations belong exclusively to the human replay.
  std::array<std::vector<unsigned char>,3> images;

 private:
  static constexpr int bytes=width*height*3;
  static constexpr mjrRect panels[]={{0,height,width,height},{0,0,width,height},
                                    {width,0,width,height},{width,height,width,height}};
  const mjModel* m;
  std::array<int,4> id{};
  OSMesaContext gl{};
  std::array<unsigned char,4> pixel{};
  mjvScene scene{};
  mjrContext context{};
  mjvOption option{};
  mjvCamera camera{};
  std::vector<unsigned char> buffer;
  bool captured=false;

  void release() {
    mjr_freeContext(&context);
    mjv_freeScene(&scene);
    OSMesaDestroyContext(gl);
  }

  void pixels(mjrRect rect,std::vector<unsigned char>& image) {
    mjr_readPixels(buffer.data(),nullptr,rect,&context);
    if (mjr_getError()) throw std::runtime_error("Policy RGB read failed");
    const int row=3*rect.width;
    image.resize(row*rect.height);
    for (int y=0;y<rect.height;++y)
      std::copy_n(buffer.data()+(rect.height-1-y)*row,row,image.data()+y*row);
  }

  void check_orientation(const mjData* d) const {
    for (int i=0;i<3;++i) {
      const auto* r=d->cam_xmat+9*id[i];
      const auto* body=d->xmat+9*m->cam_bodyid[id[i]];
      // The top camera looks down world -Z. D405 optical frames use
      // +Z forward, +Y down. MuJoCo rotates each by pi about its X axis.
      for (int j=0;j<9;++j) {
        const double expected=i?(j%3==0?body[j]:-body[j]):double(j%4==0);
        if (!(std::abs(r[j]-expected)<1e-6)) throw std::runtime_error("Wrong camera axes");
      }
    }
  }

 public:
  explicit Cameras(const mjModel* model) : m(model),buffer(4*bytes) {
    const char* names[]={"overhead","left_wrist_cam","right_wrist_cam","overview"};
    for (int i=0;i<4;++i) {
      id[i]=mj_name2id(m,mjOBJ_CAMERA,names[i]);
      if (id[i]<0) throw std::runtime_error(std::string("Missing camera ")+names[i]);
      const int body=m->cam_bodyid[id[i]];
      if (i==1 || i==2) {
        const auto* name=i==1?"left_wrist_camera":"right_wrist_camera";
        if (body!=mj_name2id(m,mjOBJ_BODY,name) ||
            m->cam_resolution[2*id[i]]!=2*width || m->cam_resolution[2*id[i]+1]!=2*height)
          throw std::runtime_error("Unexpected wrist camera mount or resolution");
      } else if (body!=0) throw std::runtime_error("Expected fixed station camera");
    }
    gl=OSMesaCreateContextExt(OSMESA_RGBA,24,8,0,nullptr);
    if (!gl) throw std::runtime_error("OSMesa setup failed");
    if (!OSMesaMakeCurrent(gl,pixel.data(),GL_UNSIGNED_BYTE,1,1)) {
      OSMesaDestroyContext(gl);
      throw std::runtime_error("OSMesa binding failed");
    }
    mjv_defaultCamera(&camera);
    camera.type=mjCAMERA_FIXED;
    mjv_defaultOption(&option);
    option.geomgroup[3]=option.sitegroup[4]=0;
    option.flags[mjVIS_FLEXEDGE]=1;
    option.flags[mjVIS_FLEXVERT]=option.flags[mjVIS_FLEXSKIN]=0;
    mjv_defaultScene(&scene);
    mjv_makeScene(m,&scene,4096);
    mjr_defaultContext(&context);
    mjr_makeContext(m,&context,mjFONTSCALE_100);
    try {
      mjr_resizeOffscreen(width*2,height*2,&context);
      mjr_setBuffer(mjFB_OFFSCREEN,&context);
      if (context.currentBuffer!=mjFB_OFFSCREEN) throw std::runtime_error("Missing policy framebuffer");
      // Check the actual readback, including RGB order and the Y reversal.
      mjr_rectangle({0,0,8,4},0,0,1,1);
      mjr_rectangle({0,4,8,4},1,0,0,1);
      std::vector<unsigned char> sample;
      pixels({0,0,8,8},sample);
      if (sample[0]<250 || sample[2]>5 || sample.back()<250 || sample[sample.size()-3]>5)
        throw std::runtime_error("Incorrect policy pixel order");
    } catch (...) {
      release();
      throw;
    }
  }

  Cameras(const Cameras&)=delete;
  Cameras& operator=(const Cameras&)=delete;
  ~Cameras() { release(); }

  // Render reference displacements from the centered reset only. Shift the
  // visual inputs to mjv_updateScene, never the simulation or the cameras.
  void wrist_calibration(mjData* d,const std::filesystem::path& frames) {
    const int plate=mj_name2id(m,mjOBJ_BODY,"plate");
    if(!captured || plate<=0 || m->body_pos[3*plate]!=0 || m->nflex!=1 ||
       m->flex_dim[0]!=1 || mj_name2id(m,mjOBJ_FLEX,"ring")!=0)
      throw std::runtime_error("Expected a centered wrist calibration");
    const auto nominal=images;
    std::unique_ptr<mjData,decltype(&mj_deleteData)> visual(mj_makeData(m),mj_deleteData);
    if(!visual) throw std::runtime_error("Missing calibration buffer");
    for(int sign:{-1,1}) {
      mj_copyData(visual.get(),m,d);
      const double dx=sign*40e-6;
      for(int i=0;i<m->ngeom;++i) if(m->geom_bodyid[i]==plate)
        visual->geom_xpos[3*i]+=dx;
      for(int i=0;i<m->flex_vertnum[0];++i)
        visual->flexvert_xpos[3*(m->flex_vertadr[0]+i)]+=dx;
      capture(visual.get());
      std::ofstream out(frames/(sign<0?"minus.rgb":"plus.rgb"),std::ios::binary);
      out.exceptions(std::ios::failbit|std::ios::badbit);
      for(const auto& image:images)
        out.write(reinterpret_cast<const char*>(image.data()),image.size());
      out.close();
    }
    capture(d);
    if(images!=nominal) throw std::runtime_error("Calibration changed the reset views");
  }

  // Call with current kinematics, before advancing the next physics step.
  void capture(mjData* d) {
    captured=false;
    check_orientation(d);
    for (int i=0;i<4;++i) {
      camera.fixedcamid=id[i];
      mjv_updateScene(m,d,&option,nullptr,&camera,mjCAT_ALL,&scene);
      mjr_render(panels[i],&scene,&context);
      if (i==3) continue;
      auto& image=images[i];
      pixels(panels[i],image);
      if (std::equal(image.begin()+3,image.end(),image.begin()))
        throw std::runtime_error("Blank policy image");
      for (int j=0;j<i;++j) if (images[j]==image)
        throw std::runtime_error("Duplicate policy views");
    }
    captured=true;
  }

  void save(const std::filesystem::path& ppm,const std::string& label) {
    if (!captured) throw std::runtime_error("Missing policy capture");
    const char* titles[]={"Overhead","Left wrist","Right wrist","Station"};
    for (int i=0;i<4;++i) {
      const auto& p=panels[i];
      const std::string title=i==3?"Station  /  "+label:titles[i];
      mjr_label({p.left,p.bottom+p.height-24,p.width,24},mjFONT_NORMAL,title.c_str(),
                .04f,.09f,.12f,1,.86f,.96f,.99f,&context);
    }
    mjr_readPixels(buffer.data(),nullptr,{0,0,2*width,2*height},&context);
    if (mjr_getError()) throw std::runtime_error("Policy mosaic read failed");
    std::ofstream file(ppm,std::ios::binary);
    file.exceptions(std::ios::failbit|std::ios::badbit);
    file<<"P6\n"<<2*width<<' '<<2*height<<"\n255\n";
    for (int y=2*height-1;y>=0;--y)
      file.write(reinterpret_cast<const char*>(buffer.data()+6*y*width),6*width);
    file.close();
  }
};
}  // namespace oring::policy
