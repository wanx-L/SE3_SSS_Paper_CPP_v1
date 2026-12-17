#include "paper_sss/soft_predicate.hpp"
#include <algorithm>
#include <iostream>
#include <stdexcept>
using namespace paper_sss;
ExactDecimal d(const char*s){return ExactDecimal::parse(s);}
void check(bool condition,const char*message){if(!condition)throw std::runtime_error(message);}
Mesh cube(const ExactDecimal&half){Mesh m;m.name="closed-cube";for(unsigned code=0;code<8;++code){Vec3 p;for(int k=0;k<3;++k)p[k]=code&(1u<<k)?half:-half;m.vertices.push_back(p);}for(int axis=0;axis<3;++axis)for(unsigned side=0;side<2;++side){std::vector<std::size_t>v;for(unsigned bits=0;bits<4;++bits){unsigned code=side<<axis,bit=0;for(int k=0;k<3;++k)if(k!=axis){if(bits&(1u<<bit))code|=1u<<k;++bit;}v.push_back(code);}m.triangles.push_back({v[0],v[1],v[3]});m.triangles.push_back({v[0],v[3],v[2]});}return m;}
int main(){try{
 std::array<Vec3,2>domain{{{d("-1"),d("-1"),d("-1")},{d("1"),d("1"),d("1")}}};
 Scene empty;empty.robot_leg=d("0.1");ProductTree t(domain);SoftClassifier clear(t,empty);check(clear.classify(0).state==SoftState::Free,"empty scene root FREE");auto child=t.split(0,SplitSide::Translation)[7];check(clear.classify(child).state==SoftState::Free&&clear.classify(child).inherited_pure_state,"pure ancestor FREE inheritance");
 Scene solid;solid.robot_leg=d("0.1");solid.meshes.push_back(cube(d("5")));ProductTree st(domain);SoftClassifier stuck(st,solid);check(stuck.classify(0).state==SoftState::Stuck,"solid containing footprint STUCK");auto sc=st.split(0,SplitSide::Rotation)[2];check(stuck.classify(sc).state==SoftState::Stuck&&stuck.classify(sc).inherited_pure_state,"pure ancestor STUCK inheritance");
 Scene touching;touching.robot_leg=d("10");touching.meshes.push_back(cube(d("1")));ProductTree on_wall(domain);SoftClassifier wall(on_wall,touching);check(wall.classify_origin(0)==SoftState::Stuck&&wall.classify(0).state==SoftState::Stuck,"closed cuboid contains entire O-box including boundary");
 Scene obstacle;obstacle.robot_leg=d("0.1");obstacle.meshes.push_back(cube(d("0.2")));ProductTree mt(domain);auto m1=mt.split(0,SplitSide::Translation)[7],m2=mt.split(m1,SplitSide::Translation)[7];SoftClassifier mixed(mt,obstacle);const auto&root=mixed.classify(0);check(root.state==SoftState::Mixed,"inside anchor alone cannot imply STUCK");const auto&leaf=mixed.classify(m2);check(leaf.state==SoftState::Free,"sufficiently separated corner cell FREE");check(std::includes(root.retained_features.begin(),root.retained_features.end(),mixed.classify(m1).retained_features.begin(),mixed.classify(m1).retained_features.end()),"feature inheritance subset");auto cached=mixed.cached_cells();mixed.classify(m2);check(mixed.cached_cells()==cached,"classification cached");
 Scene point;point.robot_leg=d("0.1");point.points.push_back({"surface-point",{d("0"),d("0"),d("0")}});ProductTree pt(domain);SoftClassifier surfaces(pt,point);check(surfaces.classify(0).state==SoftState::Mixed,"zero-thickness point obstacle retained");
 Scene pose_scene;pose_scene.points.push_back({"interior-of-filled-triangle",{d("0.25"),d("0.25"),d("0")}});ObstacleGeometry pose_obstacles(pose_scene);
 check(exact_pose_collision(pose_obstacles,{}, {d("1"),d("0"),d("0"),d("0")},d("1")).colliding,"single-pose filled triangle interior collision");
 check(!exact_pose_collision(pose_obstacles,{}, {d("0"),d("0"),d("0"),d("1")},d("1")).colliding,"single-pose half turn removes collision");
 check(exact_pose_collision(stuck.obstacles(),{}, {d("1"),d("0"),d("0"),d("0")},d("1")).colliding,"single pose completely enclosed by solid");
 Scene resource;resource.robot_leg=d("1e3000");resource.points.push_back({"must-not-drop",{d("0"),d("0"),d("0")}});ProductTree rt(domain);SoftClassifier limited(rt,resource);const auto&unresolved=limited.classify(0);check(unresolved.state==SoftState::Unresolved&&unresolved.retained_features.size()==1,"numeric resource failure must retain candidates and never imply FREE");
 auto report=classification_report(leaf,mixed);check(report.find("conservative_superset")!=std::string::npos&&report.find("planner_available\":false")!=std::string::npos,"report must not mislabel feature set or planner");
 std::cout<<"FREE/STUCK/MIXED, boundary retention, conservative inheritance and cache checks passed\n";return 0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
