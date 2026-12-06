#include "goalkeeper_clearance.h"
#include <cassert>
#include <limits>
using namespace goalkeeper_clearance;
int main() {
    Input i;i.known=i.fresh=i.in_zone=i.enabled=i.ready=i.field_valid=i.target_valid=true;
    i.fresh_window=i.slow_ball=true;i.range=.42;
    assert(decide(i)==Action::VisualKick);
    i.threat=true;assert(decide(i)==Action::Intercept);i.threat=false;
    i.range=2.;assert(decide(i)==Action::Chase);
    i.range=.8;assert(decide(i)==Action::Adjust);
    i.range=.42;i.direction_error=1.2;assert(decide(i)==Action::Adjust);
    i.direction_error=0.;i.body_error=1.;assert(decide(i)==Action::Adjust);
    i.body_error=0.;i.teammate_priority=true;assert(decide(i)==Action::Hold);i.teammate_priority=false;
    i.enabled=false;assert(decide(i)==Action::Hold);i.enabled=true;
    i.fresh=false;assert(decide(i)==Action::Hold);i.fresh=true;
    i.fresh_window=false;i.preparing=true;assert(decide(i)==Action::Prepare);
    i.preparing=false;assert(decide(i)==Action::Adjust);i.fresh_window=true;
    i.cooling=true;assert(decide(i)==Action::Prepare);i.cooling=false;
    i.blocked=true;assert(decide(i)==Action::Prepare);i.blocked=false;
    i.target_valid=false;assert(decide(i)==Action::Prepare);i.target_valid=true;
    i.retreat=true;assert(decide(i)==Action::Retreat);i.retreat=false;
    i.in_zone=false;assert(decide(i)==Action::Hold);i.in_zone=true;
    i.range=std::numeric_limits<double>::quiet_NaN();assert(decide(i)!=Action::VisualKick);
}
