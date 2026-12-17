#include "paper_sss/subdivision.hpp"
#include <algorithm>
#include <iostream>
#include <random>
#include <set>
#include <stdexcept>
using namespace paper_sss;
ExactDecimal d(const char*s){return ExactDecimal::parse(s);}
void check(bool b,const char*s){if(!b)throw std::runtime_error(s);}
// Independent oracle: identify the dimension of intersection after chart gluing.
// No production facet/principal/overlap calls are used by this oracle.
int intersection(const TemplateNode&a,const TemplateNode&b){
 if(a.chart==-1||b.chart==-1)return 3;
 auto lo=b.box.lo,hi=b.box.hi;
 if(a.chart!=b.chart){
  if(a.chart<0||b.chart<0)return -1;
  int best=-1;
  for(int sign:{-1,1}){
   auto s=d(sign==1?"1":"-1");
   if(!(a.box.lo[b.chart]<=s&&s<=a.box.hi[b.chart]&&b.box.lo[a.chart]<=s&&s<=b.box.hi[a.chart]))continue;
   int dim=0;bool ok=true;
   for(int k=0;k<4;++k)if(k!=a.chart&&k!=b.chart){auto x=lo[k]*(-s),y=hi[k]*(-s);auto l=std::max(a.box.lo[k],std::min(x,y)),h=std::min(a.box.hi[k],std::max(x,y));if(h<l)ok=false;else if(l<h)++dim;}
   if(ok)best=std::max(best,dim);
  }return best;
 }
 int dim=0;for(std::size_t k=0;k<lo.size();++k)if(int(k)!=a.chart){auto l=std::max(a.box.lo[k],lo[k]),h=std::min(a.box.hi[k],hi[k]);if(h<l)return -1;if(l<h)++dim;}return dim;
}
void verify_template(const TemplateTree&t){auto leaves=t.leaves();for(auto a:leaves){std::set<NodeId>expected,actual;for(auto b:leaves)if(a!=b&&intersection(t.node(a),t.node(b))==2)expected.insert(b);for(int k=0;k<(t.rotational()?4:3);++k)for(int s:{-1,1}){auto ns=t.neighbors(a,{k,s});actual.insert(ns.begin(),ns.end());for(auto b:ns){auto rev=t.reverse(a,{k,s});check(t.facet_neighbor(b,a,rev),"reverse direction reciprocity");}}check(actual==expected,"template oracle mismatch");}}
void verify_product(const ProductTree&t){auto leaves=t.leaves();for(auto a:leaves){std::set<NodeId>expected;auto A=t.node(a);for(auto b:leaves)if(a!=b){auto B=t.node(b);int ti=intersection(t.translations().node(A.t),t.translations().node(B.t));int ri=intersection(t.rotations().node(A.r),t.rotations().node(B.r));if((ti==2&&ri==3)||(ti==3&&ri==2))expected.insert(b);}auto out=t.all_neighbors(a);std::set<NodeId>actual(out.begin(),out.end());if(actual!=expected){std::cerr<<"product cell "<<a<<" expected "<<expected.size()<<" actual "<<actual.size()<<'\n';throw std::runtime_error("product oracle mismatch");}}}
int main(){try{
 std::array<Vec3,2>domain{{{d("-1"),d("-1"),d("-1")},{d("1"),d("1"),d("1")}}};
 TemplateTree t(domain);t.split(0);t.split(1);t.split(9);t.split(2);verify_template(t);
 TemplateTree r;r.split(0);verify_template(r);for(NodeId c=1;c<=4;++c)r.split(c);verify_template(r);r.split(5);r.split(13);r.split(21);r.split(29);r.split(37);verify_template(r);
 std::mt19937 random(42817);for(int trial=0;trial<4;++trial){ProductTree p(domain);for(int i=0;i<22;++i){auto leaves=p.leaves();auto leaf=leaves[random()%leaves.size()];auto side=random()%2?SplitSide::Translation:SplitSide::Rotation;p.split(leaf,side);if(i%7==0)verify_product(p);}verify_product(p);}
 ProductTree p(domain);check(p.tr_rule(0)==SplitSide::Translation,"TR initial");NodeId n=0;for(int i=0;i<3;++i)n=p.split(n,SplitSide::Translation).front();check(p.translations().width(p.node(n).t)==d("0.25"),"TR T quarter");check(p.tr_rule(n)==SplitSide::Rotation,"TR R threshold");n=p.split(n,SplitSide::Rotation).front();for(int i=0;i<3;++i)n=p.split(n,SplitSide::Rotation).front();check(p.tr_rule(n)==SplitSide::Translation,"TR exact tie");n=p.split(n,SplitSide::Translation).front();check(p.tr_rule(n)==SplitSide::Rotation,"TR below quarter");
 std::array<ExactDecimal,4>q{d("1"),d("-1"),d("1"),d("-1")};auto atlas=exact_atlas(q);check(atlas.size()==4,"all tied charts");for(auto&x:q)x=-x;auto antipodal=exact_atlas(q);for(std::size_t i=0;i<4;++i)check(atlas[i].coordinates==antipodal[i].coordinates,"antipodal charts");
 q={d("3"),d("-2"),d("0.001"),d("1")};auto matrix=exact_rotation_matrix(q);for(int i=0;i<3;++i)for(int j=0;j<3;++j){Ratio dot;for(int k=0;k<3;++k)dot=dot+matrix[i][k]*matrix[j][k];check(dot==Ratio(d(i==j?"1":"0")),"exact matrix orthogonality");}auto det=matrix[0][0]*(matrix[1][1]*matrix[2][2]-matrix[1][2]*matrix[2][1])-matrix[0][1]*(matrix[1][0]*matrix[2][2]-matrix[1][2]*matrix[2][0])+matrix[0][2]*(matrix[1][0]*matrix[2][1]-matrix[1][1]*matrix[2][0]);check(det==Ratio(d("1")),"exact matrix determinant");
 bool rejected=false;try{exact_atlas({});}catch(const std::exception&){rejected=true;}check(rejected,"zero q rejection");
 std::cout<<"independent adaptive template/product oracle, seams, TR and exact quaternion checks passed\n";return 0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
