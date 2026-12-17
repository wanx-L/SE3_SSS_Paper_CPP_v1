#include "paper_sss/soft_predicate.hpp"
#include <iostream>
#include <stdexcept>
using namespace paper_sss;
ExactDecimal d(const char*s){return ExactDecimal::parse(s);}
int main(){try{std::array<Vec3,2>domain{{{d("-1"),d("-1"),d("-1")},{d("1"),d("1"),d("1")}}};ProductTree tree(domain);NodeId id=0;for(int i=0;i<4;++i)id=tree.split(id,SplitSide::Translation)[7];id=tree.split(id,SplitSide::Rotation)[0];id=tree.split(id,SplitSide::Rotation)[0];for(int i=0;i<3;++i)id=tree.split(id,SplitSide::Rotation)[7];
 Scene scene;scene.robot_leg=d("1");scene.points.push_back({"identity-triangle-interior",{d("1.1875"),d("1.1875"),d("0.9375")}});FootprintBuilder builder(tree,d("1"));auto footprint=builder.build(id);FootprintQueryTrace trace;bool separate=separated_from_footprint({{rational_point(scene.points[0].position)}},footprint,&trace);if(separate)throw std::runtime_error("true identity-pose triangle point was excluded by generated footprint query");std::cout<<"leaf query branch "<<trace.terminal<<'\n';SoftClassifier classifier(tree,scene);const auto&c=classifier.classify(id);if(c.state!=SoftState::Mixed)throw std::runtime_error(std::string("deep generated-cell classification: ")+soft_state_name(c.state)+" "+std::string(c.reason));std::cout<<"depth-four physical template, full ancestor inheritance and exact filled triangle point retained\n";return 0;}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}

