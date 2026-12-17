#include "paper_sss/obstacle_geometry.hpp"
#include <iostream>
#include <stdexcept>
using namespace paper_sss;
ExactDecimal d(const char*s){return ExactDecimal::parse(s);}
Vec3 v(const char*x,const char*y,const char*z){return {d(x),d(y),d(z)};}
void check(bool b,const char*s){if(!b)throw std::runtime_error(s);}
Mesh tetra(){Mesh m;m.name="tetra";m.vertices={v("0","0","0"),v("1","0","0"),v("0","1","0"),v("0","0","1")};m.triangles={{{0,1,2}},{{0,3,1}},{{0,2,3}},{{1,3,2}}};return m;}
int main(){try{Scene scene;scene.meshes.push_back(tetra());ObstacleGeometry g(scene);check(g.solid_count()==1&&g.features().size()==14,"tetra features/solid count");check(g.locate(rational_point(v("0.1","0.1","0.1")))==PointLocation::Inside,"tetra interior");check(g.locate(rational_point(v("1","1","1")))==PointLocation::Outside,"tetra exterior");check(g.locate(rational_point(v("0","0.2","0.2")))==PointLocation::Boundary,"facet boundary");check(g.locate(rational_point(v("0","0","0")))==PointLocation::Boundary,"vertex boundary");
 for(auto&t:scene.meshes[0].triangles)std::swap(t[1],t[2]);ObstacleGeometry reversed(scene);check(reversed.locate(rational_point(v("0.1","0.1","0.1")))==PointLocation::Inside,"orientation independent parity");
 Scene open;auto m=tetra();m.triangles.resize(1);open.meshes.push_back(m);ObstacleGeometry surf(open);check(surf.solid_count()==0&&surf.locate(rational_point(v("0.1","0.1","0.1")))==PointLocation::Outside,"open mesh has surface semantics");
 Scene crossing;Mesh bad;bad.name="crossing";bad.vertices={v("-1","-1","0"),v("1","-1","0"),v("0","1","0"),v("0","0","-1"),v("0","0","1"),v("0.5","0","0")};bad.triangles={{{0,1,2}},{{3,4,5}}};crossing.meshes.push_back(bad);bool rejected=false;try{ObstacleGeometry x(crossing);}catch(const std::exception&){rejected=true;}check(rejected,"crossing facets rejected before solid classification");
 Scene nested;auto outer=tetra(),inner=tetra();outer.name="nested-shells";for(auto&x:inner.vertices)for(int k=0;k<3;++k)x[k]=x[k]*d("0.1")+d("0.1");for(auto x:inner.vertices)outer.vertices.push_back(x);for(auto t:inner.triangles){for(auto&i:t)i+=4;outer.triangles.push_back(t);}nested.meshes.push_back(outer);ObstacleGeometry cavity(nested);check(cavity.locate(rational_point(v("0.11","0.11","0.11")))==PointLocation::Outside,"even odd nested cavity");check(cavity.locate(rational_point(v("0.3","0.1","0.1")))==PointLocation::Inside,"material outside cavity");
 std::cout<<"exact parity, orientation, surfaces, self-intersections and nested shells passed\n";return 0;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
