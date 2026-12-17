#include "paper_sss/footprint.hpp"
#include <iostream>
#include <stdexcept>
using namespace paper_sss;
ExactDecimal d(const char*s){return ExactDecimal::parse(s);}
Ratio q(const char*s){return Ratio(d(s));}
void check(bool b,const char*s){if(!b)throw std::runtime_error(s);}
int main(){try{
 std::array<Vec3,2>domain{{{d("-1"),d("-1"),d("-1")},{d("1"),d("1"),d("1")}}};
 ProductTree tree(domain);FootprintBuilder builder(tree,d("2"));auto root=builder.build(0);
 check(root.single_ball&&root.rotation.whole_rotation_space&&root.rotation.shared_radius_squared==q("4")&&root.translation_radius_squared==q("3"),"whole rotation space ball");
 auto tc=tree.split(0,SplitSide::Translation);for(auto id:tc)builder.build(id);check(builder.cached_rotations()==1,"rotation cache reuse");
 auto rc=tree.split(tc[0],SplitSide::Rotation);for(auto id:rc){auto f=builder.build(id);check(f.single_ball&&f.origin_ball_redundant&&f.rotation.shared_radius_squared==q("4"),"four whole charts must be same ball");}
 for(auto id:rc){auto children=tree.split(id,SplitSide::Rotation);NodeId current=children[3];for(int depth=1;depth<=3;++depth){auto f=builder.build(current);
  Ratio maximum;for(int j=0;j<2;++j)for(auto&p:f.rotation.clusters[j]){auto distance=squared_distance(p,f.rotation.means[j]);check(!(f.rotation.shared_radius_squared<distance),"cluster point outside shared ball");if(maximum<distance)maximum=distance;}
  check(maximum==f.rotation.shared_radius_squared,"shared radius equals max of all 16 distances");
  FootprintBuilder unit(tree,d("1"));auto u=unit.build(current);check(f.rotation.shared_radius_squared==u.rotation.shared_radius_squared*q("4"),"leg squared scaling");for(int j=0;j<2;++j)for(int k=0;k<3;++k)check(f.rotation.means[j][k]==u.rotation.means[j][k]*q("2"),"mean scaling");
  if(depth==1)for(const auto&v:std::array<Vec3,2>{{{d("2"),d("-1"),d("3")},{d("-3"),d("4"),d("-2")}}}){
   auto bound=footprint_support_bounds(f,v);const auto&t=tree.translations().node(tree.node(current).t);
   for(const auto&cluster:f.rotation.clusters)for(const auto&p:cluster){Ratio value;
    for(int k=0;k<3;++k)value=value+Ratio(v[k])*(p[k]+Ratio(v[k].sign()<0?t.box.lo[k]:t.box.hi[k]));
    check(!(Ratio(bound.hi)<value),"support bound excludes exact corner footprint vertex");
   }
  }
  auto zero=footprint_support_bounds(f,{});check(zero.lo.zero()&&zero.hi.zero(),"zero support direction");
  current=tree.split(current,SplitSide::Rotation)[depth];}}
 {
  ProductTree inheritance_tree(domain);auto chart=inheritance_tree.split(0,SplitSide::Rotation)[0];auto child=inheritance_tree.split(chart,SplitSide::Rotation)[0];
  FootprintBuilder b(inheritance_tree,d("1"));auto reduced=b.build_reduced(child);
  check(reduced.ancestor_hulls.size()==3&&reduced.ancestor_hulls.front().product_node==0&&reduced.ancestor_hulls.back().product_node==child,"E.1 intersection retains full ancestor chain in order");
  const auto&raw=reduced.ancestor_hulls.back();bool protrudes=false;
  for(const auto&m:raw.rotation.means)for(const auto&component:m){auto v=component.numerator.sign()<0?Ratio(-component.numerator,component.denominator):component;auto residual=q("1")-v;if(residual<q("0")||residual*residual<raw.rotation.shared_radius_squared)protrudes=true;}
  check(protrudes,"regression: raw child hull need not fit rotation root ball");
 }
 for(const auto&x:std::array<Ratio,7>{q("0"),q("1"),q("2"),Ratio(d("1"),d("9")),q("1e-100"),q("12345678901234567890"),Ratio(d("5"),d("7"))})for(unsigned p:{0u,12u,32u}){auto b=sqrt_ratio_bounds(x,p);check(!(x<Ratio(b.lo*b.lo))&&!(Ratio(b.hi*b.hi)<x),"square root outward containment");check(b.hi-b.lo<=ExactDecimal::parse("1e-"+std::to_string(p)),"square root width");}
 bool rejected=false;try{sqrt_ratio_bounds(q("-1"));}catch(const std::exception&){rejected=true;}check(rejected,"negative radicand rejection");rejected=false;try{FootprintBuilder invalid(tree,d("0"));}catch(const std::exception&){rejected=true;}check(rejected,"nonpositive leg rejection");
 // A zero-volume rotation interval is a single pose: radius is exactly zero, not epsilon.
 TemplateNode point;point.chart=0;point.box.lo={d("-1"),d("0"),d("0"),d("0")};point.box.hi=point.box.lo;auto f=rotation_footprint(point,d("1"));check(f.shared_radius_squared==q("0"),"zero-volume rotation exact radius");check(f.means[0]==RationalPoint{q("1"),q("0"),q("0")}&&f.means[1]==RationalPoint{q("0"),q("1"),q("0")},"identity triangle");
 auto robot=exact_robot_triangle({d("3"),d("4"),d("5")},{d("0"),d("0"),d("0"),d("1")},d("2"));check(robot[1]==RationalPoint{q("1"),q("4"),q("5")},"half turn exact robot vertex");
 std::cout<<"exact clusters, scaling, chart degeneracies, cache and radical bounds passed\n";return 0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
