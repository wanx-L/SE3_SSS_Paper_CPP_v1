#include "paper_sss/pyramid_query.hpp"
#include <fstream>
#include <iostream>
#include <stdexcept>
using namespace paper_sss;
Ratio q(const char*s){return Ratio(ExactDecimal::parse(s));}
RationalPoint p(const char*x,const char*y,const char*z){return {q(x),q(y),q(z)};}
ApproximateFootprint shape(RationalPoint a,RationalPoint b,Ratio d2,Ratio t2){ApproximateFootprint out;out.rotation.means={a,b};out.rotation.shared_radius_squared=d2;out.translation_radius_squared=t2;return out;}
void check(bool value,const char*s){if(!value)throw std::runtime_error(s);}
int main(int argc,char**argv){try{
 auto f=shape(p("3","0","0"),p("0","3","0"),q("0.25"),{});FootprintQueryTrace trace;
 check(!separated_from_footprint({{p("1","1","0")}},f,&trace)&&trace.terminal=="pyramid","central pyramid must fill gap between three edge hulls");
 auto flat=shape(p("3","0","0"),p("0","3","0"),{},{});
 check(!separated_from_footprint({{p("1","1","0")}},flat),"zero-radius filled triangle");
 check(separated_from_footprint({{p("2","2","0")}},flat),"coplanar but outside filled triangle");
 auto thick=shape(p("3","0","0"),p("0","3","0"),{},q("0.25"));
 check(!separated_from_footprint({{p("1","1","0.5")}},thick),"prism tangent face");check(separated_from_footprint({{p("1","1","0.500000000000000001")}},thick),"prism exact face gap");
 auto genuine=shape(p("3","0","0"),p("0","3","0"),q("0.2"),q("0.03"));
 check(!separated_from_footprint({{p("1","1","0")}},genuine,&trace)&&trace.terminal=="pyramid","genuine biquadratic central pyramid");
 auto pyramid=footprint_pyramid(genuine);check(pyramid.active,"genuine pyramid active");
 auto dot=[](const BiquadraticPoint&a,const BiquadraticPoint&b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];};
 auto subtract=[](const BiquadraticPoint&a,const BiquadraticPoint&b){return BiquadraticPoint{a[0]-b[0],a[1]-b[1],a[2]-b[2]};};
 auto lift=[&](const RationalPoint&p){BiquadraticPoint out;for(int k=0;k<3;++k)out[k]=BiquadraticNumber(QuadraticNumber(p[k],{},pyramid.inner_squared),QuadraticNumber({}, {},pyramid.inner_squared),pyramid.outer_squared);return out;};
 for(int j=0;j<3;++j)for(int side=0;side<2;++side){auto center=j<2?genuine.rotation.means[j]:RationalPoint{};auto radius_squared=QuadraticNumber(j<2?q("0.23"):q("0.03"),j<2?q("2"):q("0"),pyramid.inner_squared);BiquadraticNumber expected(radius_squared,QuadraticNumber({}, {},pyramid.inner_squared),pyramid.outer_squared);auto residual=subtract(pyramid.vertices[2*j+side],lift(center));check(!(dot(residual,residual)-expected).sign(),"D.1.3 tangent endpoints lie exactly on their balls");}
 BiquadraticNumber dependency(QuadraticNumber(q("-4"),{},q("2")),QuadraticNumber({},q("1"),q("2")),q("8"));check(!dependency.sign(),"dependent nested radicals exact zero");
 if(argc!=2)throw std::runtime_error("fixture missing");std::ifstream input(argv[1]);if(!input)throw std::runtime_error("fixture unavailable");int n,count=0;
 while(input>>n){auto read=[&](){std::string value;input>>value;return Ratio(ExactDecimal::parse(value));};ApproximateFootprint out;for(auto&x:out.translation_center)x=read();for(auto&point:out.rotation.means)for(auto&x:point)x=read();out.rotation.shared_radius_squared=read();out.translation_radius_squared=read();Feature feature;for(int j=0;j<n;++j){RationalPoint point;for(auto&x:point)x=read();feature.vertices.push_back(point);}int expected;input>>expected;bool actual=separated_from_footprint(feature,out,&trace);if(actual!=bool(expected)){std::cerr<<"case "<<count<<" expected "<<expected<<" actual "<<actual<<" terminal "<<trace.terminal<<'\n';throw std::runtime_error("independent three-ball hull oracle mismatch");}++count;}
 check(count==120,"fixture count");std::cout<<count<<" independent exact hull cases plus central-pyramid and flat-prism regressions passed\n";return 0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
