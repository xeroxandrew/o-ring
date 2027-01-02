// Register a reset against two render-only displacements along world X.
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace {
constexpr int panel=640*360*3;
constexpr double reference_um=40, bound_um=25;
using Image=std::vector<unsigned char>;

Image read_views(const char* path) {
  std::ifstream in(path,std::ios::binary);
  Image data(3*panel);
  if(!in.read(reinterpret_cast<char*>(data.data()),data.size()) ||
     in.peek()!=std::char_traits<char>::eof() || in.bad())
    throw std::runtime_error("Expected three 640 x 360 RGB views");
  return data;
}

struct Estimate {
  double um;
  bool valid;
};

struct Evidence {
  double energy=0,minus=0,plus=0,cross=0,minus_dot=0,plus_dot=0;

  void add(double m,double p,double observed) {
    minus+=m*m;
    plus+=p*p;
    cross+=m*p;
    energy+=observed*observed;
    minus_dot+=m*observed;
    plus_dot+=p*observed;
  }

  // A raster edge can light up different pixels on either side of zero.
  // Fit both one-sided templates through the nominal image and choose the
  // nonnegative scale that explains the most squared RGB change.
  Estimate fit() const {
    // Reject weak references (less than 16 samples at 16 levels of
    // contrast) and directions with a cosine similarity of 0.5 or more.
    if(minus<4096 || plus<4096 || cross>=.5*std::sqrt(minus*plus)) return {0,false};
    if(energy==0) return {0,true};
    const double a=std::max(0.,minus_dot)/minus,b=std::max(0.,plus_dot)/plus;
    const double left=a*minus_dot,right=b*plus_dot;
    const double um=reference_um*(left>right?-a:b);
    // Require a unique direction and at least 25% explained change.
    return {um,left!=right && std::max(left,right)>=.25*energy};
  }
};

struct Result {
  double left,right,fused,applied;
  bool accepted;
};

Result register_views(const Image& nominal,const Image& minus,const Image& plus,const Image& observed) {
  std::array<Evidence,2> wrists{};
  Evidence both;
  // The first panel is overhead. Only wrist pixels enter the estimate.
  for(int i=panel;i<3*panel;++i) {
    const int m=minus[i]-nominal[i],p=plus[i]-nominal[i],o=observed[i]-nominal[i];
    wrists[i/panel-1].add(m,p,o);
    both.add(m,p,o);
  }
  const auto l=wrists[0].fit(),r=wrists[1].fit(),f=both.fit();
  const bool agree=l.um*r.um>0 || (l.um==0 && r.um==0);
  const bool accept=l.valid && r.valid && f.valid && agree && std::abs(l.um-r.um)<=10;
  return {l.um,r.um,f.um,accept?std::clamp(f.um,-bound_um,bound_um):0.,accept};
}

void test() {
  Image center(3*panel,128),minus=center,plus=center,observation=center;
  // Opposite image motion and unequal contrast in the two views.
  auto shift=[&](Image& view,int left,int right) {
    std::fill_n(view.begin()+panel,300,128+left);
    std::fill_n(view.begin()+2*panel,300,128-2*right);
  };
  shift(minus,-40,-40);
  shift(plus,40,40);
  auto measure=[&] {return register_views(center,minus,plus,observation);};
  for(int dx:{0,-17,9,-52,52}) {
    shift(observation,dx,dx);
    observation[0]=0;
    auto result=measure();
    if(!result.accepted || std::abs(result.fused-dx)>1e-10 ||
       std::abs(result.applied-std::clamp(dx,-25,25))>1e-10)
      throw std::runtime_error("Unexpected wrist estimate");
  }
  auto reject=[&] {
    auto result=measure();
    if(result.accepted || result.applied!=0) throw std::runtime_error("Missing wrist fallback");
  };
  shift(observation,-16,16);
  reject();
  shift(observation,4,18);
  reject();
  shift(observation,14,14);
  std::fill_n(observation.begin()+panel+1000,300,0);
  reject();
  observation=center;
  minus=plus;
  reject();
  minus=plus=center;
  reject();
}
}  // namespace

int main(int argc,char** argv) try {
  if(argc==2 && std::string_view(argv[1])=="--test") {
    test();
    return 0;
  }
  if(argc!=6) throw std::runtime_error("Usage: oring_wrist nominal.rgb minus.rgb plus.rgb observed.rgb out.csv");
  const auto r=register_views(read_views(argv[1]),read_views(argv[2]),read_views(argv[3]),read_views(argv[4]));
  std::ofstream out(argv[5]);
  out.exceptions(std::ios::failbit|std::ios::badbit);
  out<<std::setprecision(17)<<r.left<<','<<r.right<<','<<r.fused<<','<<r.applied<<','<<r.accepted<<'\n';
  out.close();
  return 0;
} catch(const std::exception& e) {
  std::cerr<<e.what()<<'\n';
  return 1;
}
