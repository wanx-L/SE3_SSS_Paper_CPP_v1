#include "paper_sss/scene.hpp"
#include <filesystem>
#include <iostream>
#include <fstream>
#include <functional>
#include <algorithm>
#include <map>
#include <stdexcept>
#include <vector>
using namespace paper_sss;
void require(bool b,const char*m){if(!b)throw std::runtime_error(m);}
void rejects(const std::function<void()>&f){bool caught=false;try{f();}catch(const std::exception&){caught=true;}require(caught,"expected input rejection");}
int run(const std::vector<std::string>&args){try{if(args.size()!=3)return 2;const auto dir=std::filesystem::u8path(args[2]);const auto D=ExactDecimal::parse;
 std::map<std::string,std::function<void()>> cases;
 cases["decimal_oracle"]=[&]{std::ifstream in(dir/"decimal_oracle.tsv");std::string a,b,plus,minus,times,less;std::size_t count=0;while(in>>a>>b>>plus>>minus>>times>>less){auto x=D(a),y=D(b);require(x+y==D(plus),"oracle addition");require(x-y==D(minus),"oracle subtraction");require(x*y==D(times),"oracle multiplication");require((x<y)==(less=="1"),"oracle comparison");++count;}require(count==200,"oracle row count");};
 cases["decimal"]= [&]{require(D("0.1")+D("0.2")==D("0.3"),"exact sum");require(D("-0e5")==D("0"),"zero canonical");require(D("1e150")+D("1")-D("1e150")==D("1"),"large cancellation");require(D("1e-500")*D("1e-500")==D("1e-1000"),"tiny exact product");require(D("2.50").str()=="25e-1","canonical representation");rejects([&]{D("nan");});rejects([&]{D("1e5000");});};
 cases["integer"]= [&]{require(D("18446744073709551615").unsigned_integer()==UINT64_MAX,"uint64 max");require(D("4e5").unsigned_integer()==400000,"exponent integer");rejects([&]{D("18446744073709551616").unsigned_integer();});rejects([&]{D("4.5").unsigned_integer();});rejects([&]{D("-1").unsigned_integer();});};
 cases["preserve_input_orientation"]=[&]{auto s=load_input(dir/"inward_tetra.off");require(s.meshes[0].triangles[0]==Triangle{0,1,2},"loader must preserve source face orientation");require(s.meshes[0].topology.reoriented_faces==0&&s.meshes[0].topology.diagnostic_orientation_changes==4,"normalization must be diagnostic only");};
 cases["triangle"]= [&]{auto s=load_input(dir/"triangle.off");auto t=s.meshes[0].topology;require(!t.closed&&t.edges==3&&t.boundary_edges==3&&t.components==1&&s.meshes[0].edges.size()==3&&s.meshes[0].vertex_faces[0].size()==1,"open triangle topology");require(!s.planning_input_complete(),"no invented planner defaults");};
 cases["tiny_triangle"]= [&]{auto s=load_input(dir/"tiny_triangle.off");require(s.meshes[0].triangles.size()==1,"tiny nonzero triangle retained");};
 cases["noff"]= [&]{auto a=load_input(dir/"legacy_noff.off"),b=load_input(dir/"normal_noff.off");require(a.meshes[0].vertices==b.meshes[0].vertices,"NOFF geometry");require(!a.warnings.empty(),"legacy warning");};
 cases["cube"]= [&]{auto s=load_input(dir/"skew.cube");auto&m=s.meshes[0];require(m.topology.closed&&m.topology.edges==18&&m.vertices.size()==8&&m.triangles.size()==12,"CUBE topology");require(m.vertices[3][0]==D("1.25"),"skew basis preserved");};
 cases["exact_json"]= [&]{auto s=load_input(dir/"exact.json");require(s.epsilon==D("0.123456789012345678901234567890123456789"),"JSON lexeme preservation");require(!s.warnings.empty()&&s.sources.size()==1,"comment/provenance");require(s.start->encoding==OrientationEncoding::RawQuaternion,"raw quaternion preserved");};
 cases["huge_json"]= [&]{auto s=load_input(dir/"huge.json");require(s.robot_leg==D("1e500"),"JSON must not overflow through double");};
 cases["override"]= [&]{InputOptions o;o.epsilon="0.000000000000000000001";o.max_boxes="100000000";auto s=load_input(dir/"exact.json",o);require(s.epsilon==D(*o.epsilon)&&s.max_boxes==100000000,"command override");require(std::any_of(s.parameters.begin(),s.parameters.end(),[](const auto&p){return p.source=="command-line --max-boxes";}),"override trace");};
 cases["features"]= [&]{auto s=load_input(dir/"features.json");require(s.points.size()==3&&s.edges.size()==1&&s.faces.size()==1,"named features");require(s.points[0].name==u8"原点","UTF8 name");};
 for(const auto&name:{"vertices_object.json","faces_object.json","nested_duplicate.json","zero.off","bad_index.off","duplicate.off","polygon.off","fan.off","nonmanifold.off","degenerate.cube","cube_trailing.cube","unknown_point.json","duplicate_key.json","malformed.json","trailing.json","tag_string.json","zero_quaternion.json","outside.json","bad_budget.json","leading_zero.json"}){auto n=std::string(name);cases[n]=[&,n]{rejects([&]{load_input(dir/n);});};}
 auto it=cases.find(args[1]);if(it==cases.end())throw std::runtime_error("unknown test");it->second();std::cout<<"PASS "<<args[1]<<'\n';return 0;}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
#ifdef _WIN32
int wmain(int argc,wchar_t**argv){std::vector<std::string>a;for(int i=0;i<argc;++i)a.push_back(std::filesystem::path(argv[i]).u8string());return run(a);}
#else
int main(int argc,char**argv){return run(std::vector<std::string>(argv,argv+argc));}
#endif
