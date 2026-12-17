#include "paper_sss/ice_cream_query.hpp"
#include <fstream>
#include <iostream>
#include <stdexcept>
using namespace paper_sss;
Ratio q(const char*s){return Ratio(ExactDecimal::parse(s));}
RationalPoint p(const char*x,const char*y,const char*z){return {q(x),q(y),q(z)};}
void check(bool value,const char*s){if(!value)throw std::runtime_error(s);}
int main(int argc,char**argv){try{
 auto geometry=ice_cream_geometry({},p("5","0","0"),q("9"));IceCreamQueryTrace trace;
 check(!separated_from_ice_cream({{p("1.6","1.2","0")}},geometry,{},&trace),"side contact");
 check(!separated_from_ice_cream({{p("1","0","0")}},geometry,{},&trace)&&trace.terminal=="cone-interior","interior material");
 check(!separated_from_ice_cream({{p("1.6","0.5","0"),p("1.6","1.8","0")}},geometry,{},&trace)&&trace.edge_crossing_roots>0,"edge crossing must not rely on normal-extrema condition");
 check(!separated_from_ice_cream({{p("1.6","1.25","-1"),p("1.6","1.25","1")}},geometry,q("0.0016"),&trace)&&trace.edge_stationary_generators>0,"edge nonzero stationary tangency");
 check(separated_from_ice_cream({{p("1.6","1.25","-1"),p("1.6","1.25","1")}},geometry,q("0.00159999999999999999")),"exact threshold gap");
 check(!separated_from_ice_cream({{p("1.6","-4","-4"),p("1.6","4","-4"),p("1.6","0","4")}},geometry,{},&trace)&&trace.facet_axis_tests>0,"facet interior ellipse/axis reduction");
 check(separated_from_ice_cream({{p("-1","2","0")}},geometry,{}),"clear point");
 check(!separated_from_ice_cream({{p("1","1","0")}},ice_cream_geometry({},p("1","0","0"),q("4")),{}),"inside-ball apex degeneration");
 if(argc!=2)throw std::runtime_error("missing oracle fixture");std::ifstream input(argv[1]);if(!input)throw std::runtime_error("oracle fixture unavailable");int count=0,n;
 while(input>>n){auto read=[&](){std::string value;input>>value;return Ratio(ExactDecimal::parse(value));};RationalPoint apex,center;for(auto&x:apex)x=read();for(auto&x:center)x=read();auto r2=read(),s2=read();Feature f;for(int i=0;i<n;++i){RationalPoint point;for(auto&x:point)x=read();f.vertices.push_back(point);}int expected;input>>expected;bool actual=separated_from_ice_cream(f,ice_cream_geometry(apex,center,r2),s2,&trace);if(actual!=bool(expected)){std::cerr<<"oracle case "<<count<<" expected "<<expected<<" actual "<<actual<<" terminal "<<trace.terminal<<'\n';throw std::runtime_error("independent icc oracle mismatch");}++count;}
 check(count==150,"oracle count");std::cout<<count<<" independent Fraction icc cases and targeted boundary branches passed\n";return 0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
