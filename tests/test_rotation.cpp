#include "paper_sss/rotation_bounds.hpp"
#include <fstream>
#include <iostream>
#include <stdexcept>
using namespace paper_sss;
ExactDecimal d(const std::string&s){return ExactDecimal::parse(s);}
void check(bool ok,const char*s){if(!ok)throw std::runtime_error(s);}
int main(int argc,char**argv){try{if(argc!=2)throw std::runtime_error("fixture argument missing");std::ifstream f(argv[1]);check(bool(f),"missing oracle");std::string a,b,c;unsigned cases=0;
 while(f>>a>>b>>c){PoseInput pose;pose.orientation={d(a),d(b),d(c)};std::array<ExactDecimal,4>gold;for(auto&x:gold){std::string s;f>>s;x=d(s);}for(unsigned precision:{12u,32u,64u}){auto out=enclose_rotation(pose,precision);auto tol=d("1e-145"),width=d("2e-"+std::to_string(precision));for(int k=0;k<4;++k){if(!(out.quaternion[k].lo<=gold[k]+tol&&gold[k]-tol<=out.quaternion[k].hi)){std::cerr<<"case "<<cases<<" precision "<<precision<<" component "<<k<<" lo="<<out.quaternion[k].lo.str()<<" hi="<<out.quaternion[k].hi.str()<<" gold="<<gold[k].str()<<"\n";throw std::runtime_error("independent rotation oracle outside interval");}check(out.quaternion[k].hi-out.quaternion[k].lo<=width,"enclosure width");}check(!out.possible_charts.empty(),"empty chart candidates");}++cases;}
 PoseInput near;near.orientation={d("89.99999999999999999999"),d("0"),d("0")};auto broad=enclose_rotation(near,12),narrow=enclose_rotation(near,32);check(!broad.chart_membership_resolved&&narrow.chart_membership_resolved&&narrow.certified_charts==std::vector<int>({0}),"refinement must resolve near seam");
 PoseInput tie;tie.orientation={d("90"),d("0"),d("0")};auto ambiguous=enclose_rotation(tie);check(!ambiguous.chart_membership_resolved&&ambiguous.certified_charts.empty()&&ambiguous.possible_charts==std::vector<int>({0,3}),"trig tie must remain unresolved");
 PoseInput exact;exact.orientation={d("180"),d("0"),d("0")};auto resolved=enclose_rotation(exact);check(resolved.chart_membership_resolved&&resolved.certified_charts==std::vector<int>({3}),"exact quadrant");
 exact.encoding=OrientationEncoding::RawQuaternion;exact.orientation={d("1"),d("1"),d("1"),d("1")};resolved=enclose_rotation(exact);check(resolved.chart_membership_resolved&&resolved.certified_charts.size()==4,"exact projective tie");
 for(const char*num:{"-1","0","1","7.125","-100000000.0001"})for(const char*den:{"3","-7","0.125"}){auto a0=d(num),b0=d(den);auto q=decimal_quotient_bounds(a0,b0,16);auto lo=q.first*b0,hi=q.second*b0;if(b0.sign()<0)std::swap(lo,hi);check(lo<=a0&&a0<=hi,"rounded division inequalities");}
 std::cout<<cases<<" independent high-precision orientations at 12/32/64 places, ties and signed division passed\n";return 0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}

