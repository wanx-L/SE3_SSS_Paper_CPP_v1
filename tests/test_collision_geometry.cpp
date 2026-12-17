#include "paper_sss/collision_geometry.hpp"
#include <iostream>
#include <stdexcept>
using namespace paper_sss;
ExactDecimal d(const char*s){return ExactDecimal::parse(s);}
Ratio q(const char*s){return Ratio(d(s));}
RationalPoint p(const char*x,const char*y,const char*z){return {q(x),q(y),q(z)};}
Feature f(std::initializer_list<RationalPoint>x){return {std::vector<RationalPoint>(x)};}
void check(bool x,const char*s){if(!x)throw std::runtime_error(s);}
void distance(const Feature&a,const Feature&b,const Ratio&expected){auto x=feature_distance_squared(a,b),y=feature_distance_squared(b,a);check(x.squared==expected&&y.squared==expected,"exact distance or symmetry");check(squared_distance(x.first,x.second)==expected,"distance witness");}
int main(){try{
 auto tri=f({p("0","0","0"),p("1","0","0"),p("0","1","0")});
 distance(f({p("0.2","0.2","3")}),tri,q("9"));distance(f({p("2","2","0")}),tri,Ratio(d("9"),d("2")));
 distance(f({p("0","0","0"),p("1","0","0")}),f({p("0.5","-1","2"),p("0.5","1","2")}),q("4"));
 distance(f({p("0","0","0"),p("1","0","0")}),f({p("0","2","0"),p("1","2","0")}),q("4"));
 distance(f({p("0.2","0.2","-1"),p("0.2","0.2","1")}),tri,q("0"));
 distance(f({p("-1","0.2","0"),p("1","0.2","0")}),tri,q("0"));
 distance(f({p("0","0","1"),p("1","0","1"),p("0","1","1")}),tri,q("1"));
 distance(f({p("0.2","0.2","-1"),p("0.2","0.2","1"),p("0.8","0.2","0")}),tri,q("0"));
 distance(f({p("0","0","2"),p("0","0","2"),p("0","0","2")}),tri,q("4"));
 distance(f({p("0","0","2"),p("1","0","2"),p("2","0","2")}),tri,q("4"));
 ExactBall ball{p("0","0","0"),{q("1"),q("0")}};
 check(!separated_from_ball(f({p("1","0","0")}),ball),"tangent ball must not be separated");
 auto tiny=ExactDecimal::parse("1e-80"),one=d("1");RationalPoint outside{Ratio(one+tiny),q("0"),q("0")};check(separated_from_ball({{outside}},ball),"tiny exact separation must not use tolerance");
 check(!separated_from_capsule(f({p("0.5","1","0")}),p("0","0","0"),p("1","0","0"),{q("1"),q("0")}),"capsule tangency");
 check(compare_squared_to_radius(q("10"),{q("2"),q("3")})>0&&compare_squared_to_radius(q("9"),{q("2"),q("3")})<0,"two radical threshold");
 check(compare_squared_to_radius(q("4"),{q("1"),q("1")})==0,"radical equality");
 for(auto rad:{q("0"),q("2"),q("4"),Ratio(d("1"),d("9"))})for(int a=-2;a<=2;++a)for(int b=-2;b<=2;++b){QuadraticNumber x(Ratio(ExactDecimal::parse(std::to_string(a))),Ratio(ExactDecimal::parse(std::to_string(b))),rad);QuadraticNumber zero({}, {},rad),oneq(q("1"),{},rad);check((x-x).sign()==0,"quadratic cancellation");if(x.sign()){check(((x/x)-oneq).sign()==0,"quadratic division including square radicands");check((x*(oneq/x)-oneq).sign()==0,"quadratic inverse");}check((zero-x).sign()==-x.sign(),"quadratic sign symmetry");}
 auto beyond_filter_grid=ExactDecimal::parse("1e-150");QuadraticNumber near_negative(Ratio(-d("1")-beyond_filter_grid),q("1"),q("1"));check(near_negative.sign()<0,"certified filter must fall back for negative gap below its grid");QuadraticNumber near_positive(q("-1"),Ratio(d("1")+beyond_filter_grid),q("1"));check(near_positive.sign()>0,"certified filter must fall back for positive gap below its grid");
 auto cone=ice_cream_geometry(p("0","0","0"),p("2","0","0"),q("1"));check(cone.kind==IceCreamKind::TangentConeAndBall&&cone.base_center==p("1.5","0","0")&&cone.base_radius_squared==q("0.75"),"corrected Lemma 5.3.1");
 for(auto apex:{p("0","0","0"),p("1","0","0"),p("0.5","0","0")})check(ice_cream_geometry(apex,p("0","0","0"),q("1")).kind==IceCreamKind::Ball,"inside/on/coincident apex must reduce to ball");
 check(ice_cream_geometry(p("0","0","0"),p("0","0","0"),q("0")).kind==IceCreamKind::Ball,"zero radius coincident");
 check(ice_cream_geometry(p("0","0","0"),p("2","0","0"),q("0")).kind==IceCreamKind::Segment,"zero radius outside apex reduces to segment");
 for(const char*radius:{"0.1","0.5","1","3"}){auto geometry=ice_cream_geometry(p("1","2","3"),p("4","6","3"),q(radius));auto cv=vector_subtract(geometry.base_center,geometry.apex),co=vector_subtract(geometry.base_center,geometry.ball_center);check(vector_dot(co,co)+geometry.base_radius_squared==q(radius),"tangent circle lies on sphere");check(vector_dot(co,cv)+geometry.base_radius_squared==q("0"),"tangent radius orthogonal to generator");}
 bool rejected=false;try{ice_cream_geometry({}, {},q("-1"));}catch(const std::exception&){rejected=true;}check(rejected,"negative ball radius rejection");
 // Growth regression: repeated exact fractions should reduce, not balloon exponentially.
 Ratio x(d("1"),d("3"));for(int i=0;i<100;++i)x=x*q("3")/q("3");check(x==Ratio(d("1"),d("3"))&&x.denominator.str()=="3","rational reduction growth regression");
 std::cout<<"exact boundary distances, degeneracies, tangent cones, surd signs and rational growth passed\n";return 0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
