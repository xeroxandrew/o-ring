// Reconstruct all four previews before reading the archived commands.
#include "../robotics/policy.h"
#include "preview.h"
#include <bit>
#include <cstring>
#include <iostream>

namespace {
using namespace oring::policy;
using Pairs=std::array<std::array<State,2>,5>;
using Tape=std::array<Chunk,4>;
static_assert(sizeof(State)==14*4 && std::endian::native==std::endian::little);

State read_state(std::istream& in) {
  State q;
  if(!in.read(reinterpret_cast<char*>(q.data()),sizeof q))
    throw std::runtime_error("Missing stride input");
  for(float x:q) if(!std::isfinite(x)) throw std::runtime_error("Nonfinite stride input");
  return q;
}

Tape predict(const Pairs& train,const State& measured) {
  std::array<double,14> stride{};
  for(int j=0;j<14;++j) if(j%7!=6) {
    std::array<double,5> steps;
    for(int i=0;i<5;++i) steps[i]=double(train[i][1][j])-train[i][0][j];
    std::sort(steps.begin(),steps.end());
    stride[j]=steps[2];
  }
  // Keep the stride in double precision even if the second float target
  // rounds to the starting angle. Do not reconstruct it from that target.
  Tape result;
  for(int i=0;i<4;++i) result[i]=PreviewPlan::fixed_targets(4*i,measured,stride,1.775);
  return result;
}

struct Difference {
  int knots=0,unique=0,applied=0;
  double peak=0;
};

Difference compare(const Tape& predicted,const Tape& archived) {
  Difference diff;
  for(int i=0;i<4;++i) for(int k=0;k<16;++k) {
    const State& a=predicted[i][k];
    const State& b=archived[i][k];
    if(i && k<12 && std::memcmp(b.data(),archived[i-1][k+4].data(),sizeof b))
      throw std::runtime_error("Archived preview changed at boundary");
    for(int j=0;j<14;++j) {
      if(!std::isfinite(a[j]) || (j%7==6 && a[j]!=b[j]))
        throw std::runtime_error("Invalid target or different clip schedule");
      if(j%7!=6) diff.peak=std::max(diff.peak,std::abs(double(a[j])-b[j]));
    }
    if(std::memcmp(a.data(),b.data(),sizeof a)) {
      ++diff.knots;
      if(i==0 || k>=12) ++diff.unique;
      if(k<4) ++diff.applied;
    }
  }
  return diff;
}

void test() {
  Pairs train{};
  for(int i=0;i<5;++i) {
    train[i][0][0]=i;
    train[i][1][0]=2*i-1;
    train[i][1][7]=-2;
    train[i][1][2]=0x1p-26f;
  }
  State q{};
  q[0]=5;
  q[2]=1;
  const auto tape=predict(train,q);
  if(tape[0][0]!=q || tape[0][1][0]!=6 || tape[0][1][7]!=-2 ||
     tape[0][1][2]!=1 || tape[0][11][2]<=1 || compare(tape,tape).knots)
    throw std::runtime_error("Incorrect measured-start reconstruction");
  auto old=tape;
  // Absolute knot 8 occurs in three chunks and executes only once.
  for(int i=0;i<3;++i) old[i][8-4*i][1]=.125f;
  old[3][15][8]=-.5f;
  const auto diff=compare(tape,old);
  if(diff.knots!=4 || diff.unique!=2 || diff.applied!=1 || diff.peak!=.5)
    throw std::runtime_error("Incorrect preview difference");
  old[1][4][1]=0;
  try { compare(tape,old); }
  catch(const std::runtime_error&) { return; }
  throw std::runtime_error("Accepted inconsistent archive");
}
}  // namespace

int main(int argc,char** argv) try {
  if(argc==2 && std::string_view(argv[1])=="--test") { test(); return 0; }
  if(argc!=1) throw std::runtime_error("Unexpected stride arguments");
  Pairs train;
  for(auto& pair:train) for(auto& q:pair) q=read_state(std::cin);
  const auto tape=predict(train,read_state(std::cin));
  Tape archived;
  for(auto& chunk:archived) chunk=oring::policy::read_chunk(std::cin);
  if(std::cin.peek()!=std::char_traits<char>::eof() || !std::cin.eof() || std::cin.bad())
    throw std::runtime_error("Trailing stride data");
  const auto diff=compare(tape,archived);
  std::cout<<std::setprecision(17)<<"{\"changed_knots\":"<<diff.knots
           <<",\"changed_unique_knots\":"<<diff.unique<<",\"changed_targets\":"<<diff.applied
           <<",\"max_joint_delta_rad\":"<<diff.peak<<"}\n";
} catch(const std::exception& e) {
  std::cerr<<e.what()<<'\n';
  return 1;
}
