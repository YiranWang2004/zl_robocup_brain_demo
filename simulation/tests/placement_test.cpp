#include "placement.h"
#include <cassert>
#include <set>

using namespace rcss;
int main() {
    for (int n : {3,5}) for (auto field : {Field::Large,Field::Middle})
    for (bool home : {false,true}) for (Side start : {Side::Left,Side::Right}) {
        std::set<std::pair<double,double>> positions;
        for (int id=1;id<=n;++id) {
            Placement place({"Test",29,id,n},field,start);
            Frame f{};
            f.home = home;
            auto& b = f.body.emplace();
            bool left = home == (start == Side::Left);
            for (auto phase : {"first_half","second_half","first_extra_half","second_extra_half"}) {
                f.phase = phase;
                f.game.state = 0;
                auto step = place.update(f);
                assert(step.beam && step.waiting && !step.reset && place.onLeft()==left);
                auto target = *step.beam;
                if (f.phase=="first_half") assert(positions.emplace(target.x,target.y).second);
                assert(target.x<0 && target.x>-(field==Field::Large ? 11. : 7.));
                assert(std::abs(target.y)==(field==Field::Large ? 7.5 : 5.));
                assert(target.y*(left ? 1 : -1)*target.yawDegrees<0);
                b.time+=.02;
                f.position.setZero();
                step=place.update(f);
                assert(!step.beam && step.waiting);
                b.time+=.02;
                f.position={target.x*(left?1:-1),target.y,.9};
                b.orientation=Eigen::AngleAxisd(target.yawDegrees*M_PI/180+(left?0:M_PI),Eigen::Vector3d::UnitZ());
                step=place.update(f);
                assert(step.reset && !step.waiting && !step.beam);
                b.time+=.02;
                step=place.update(f);
                assert(!step.reset && !step.beam && place.onLeft()==left);
                f.game.state=3;
                b.time+=.02;
                assert(!place.update(f).beam);
                left=!left;
            }
        }
    }
    Placement place({"Test",29,1,3},Field::Large,Side::Left);
    Frame f{};
    f.position.setZero();
    f.body.emplace().orientation.setIdentity();
    f.phase="second_half";
    f.game.state=3;
    assert(!place.update(f).beam);
    f.penalty="pushing";
    f.body->time+=.02;
    assert(!place.update(f).reset);
    for(int i=0;i<2;++i) {
        f.body->time+=.02;
        f.position.y()+=1;
        assert(place.update(f).reset);
        f.body->time+=.02;
        assert(!place.update(f).reset);
    }
    f.phase="first_extra_half";
    f.game.state=0;
    assert(place.update(f).beam);
    f.body->time+=2.1;
    try { place.update(f); assert(false); } catch(const std::runtime_error&) {}
}
