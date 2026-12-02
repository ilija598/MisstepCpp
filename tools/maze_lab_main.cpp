#include "maze_generator.hpp"
#include "misstep_detector.hpp"
#include "route_tracker.hpp"
#include "shift_system.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {
constexpr std::array<MazePosition,4> kDirections{{{0,-1},{0,1},{-1,0},{1,0}}};
std::size_t Index(const Maze& m, MazePosition p) { return std::size_t(p.y)*m.width()+p.x; }
int Distance(MazePosition a,MazePosition b) { return std::abs(a.x-b.x)+std::abs(a.y-b.y); }
std::string Position(MazePosition p) { return "("+std::to_string(p.x)+","+std::to_string(p.y)+")"; }
std::string Position(std::optional<MazePosition> p) { return p?Position(*p):"none"; }
std::uint64_t RandomSeed() { std::random_device r; return (std::uint64_t(r())<<32)|r(); }
std::uint64_t Number(const std::string& s) {
    if(s.empty()||s[0]=='-') throw std::invalid_argument("invalid number: "+s);
    std::size_t n=0; auto v=std::stoull(s,&n); if(n!=s.size()) throw std::invalid_argument("invalid number: "+s); return v;
}
int Dimension(const std::string& s) {
    const auto value=Number(s);
    if(value>static_cast<std::uint64_t>(std::numeric_limits<int>::max()))
        throw std::invalid_argument("dimension too large");
    return static_cast<int>(value);
}
void Save(const std::string& path,const std::string& value) {
    std::ofstream file(path,std::ios::binary|std::ios::trunc);
    if(!file || !(file<<value)) throw std::runtime_error("write failed: "+path);
}
std::string Marked(const Maze& m,MazePosition player,
                   std::optional<MazePosition> closed={},std::optional<MazePosition> opened={}) {
    std::string text;
    for(int y=0;y<m.height();++y) { for(int x=0;x<m.width();++x) {
        MazePosition p{x,y}; char c=m.isWalkable(x,y)?'1':'0';
        if(p==closed)c='X'; if(p==opened)c='O'; if(p==player)c='P';
        if(p==m.start())c='S'; if(p==m.exit())c='E'; text+=c;
    } text+='\n'; } return text;
}
struct Metrics { MazeMetrics m; int components=0,playerExit=-1; long long cycles=0; };
Metrics Measure(const Maze& maze,MazePosition player) {
    Metrics a; a.m=maze.validate().metrics;
    std::vector<char> seen(std::size_t(maze.width())*maze.height());
    for(int y=0;y<maze.height();++y) for(int x=0;x<maze.width();++x) {
        MazePosition p{x,y}; if(!maze.isWalkable(x,y)||seen[Index(maze,p)]) continue;
        ++a.components; std::deque<MazePosition> q{p}; seen[Index(maze,p)]=1;
        while(!q.empty()) { auto c=q.front();q.pop_front(); for(auto d:kDirections) {
            MazePosition n{c.x+d.x,c.y+d.y};
            if(maze.isWalkable(n.x,n.y)&&!seen[Index(maze,n)]) { seen[Index(maze,n)]=1;q.push_back(n); }
        } }
    }
    a.cycles=static_cast<long long>(a.m.edges)-static_cast<long long>(a.m.walkableCells)+a.components;
    auto route=FindShortestPath(maze,player,maze.exit()); if(!route.empty())a.playerExit=int(route.size())-1;
    return a;
}
void PrintMetrics(std::ostream& out,const Metrics& a,const Metrics* b=nullptr) {
    const auto line=[&](const char* name,long long x,long long y) {
        out<<std::left<<std::setw(25)<<name<<x;
        if(b)out<<" -> "<<y<<" ("<<std::showpos<<y-x<<std::noshowpos<<")";
        out<<'\n';
    };
    const auto& n=b?*b:a;
    line("Vertices V",a.m.walkableCells,n.m.walkableCells);
    line("Edges E",a.m.edges,n.m.edges);
    line("Components C",a.components,n.components);
    line("Cycle rank E-V+C",a.cycles,n.cycles);
    line("Dead ends",a.m.deadEnds,n.m.deadEnds);
    line("Junctions",a.m.junctions,n.m.junctions);
    line("Longest corridor",a.m.longestCorridorSegment,n.m.longestCorridorSegment);
    line("Start-to-exit BFS",a.m.shortestPathLength,n.m.shortestPathLength);
    line("Player-to-exit BFS",a.playerExit,n.playerExit);
    line("Open 2x2",a.m.openTwoByTwoBlocks,n.m.openTwoByTwoBlocks);
    out<<"Walkable %               "<<std::fixed<<std::setprecision(2)<<a.m.walkablePercentage;
    if(b)out<<" -> "<<n.m.walkablePercentage<<" ("<<std::showpos
            <<n.m.walkablePercentage-a.m.walkablePercentage<<std::noshowpos<<")";
    out<<'\n';
}
void PrintTrace(std::ostream& out,const ShiftTrace& trace,ShiftStrategy strategy) {
    out<<"CANDIDATE SEARCH (production enumeration order, "<<trace.candidates.size()
       <<" evaluated pairs):\n";
    for(std::size_t i=0;i<trace.candidates.size();++i) {
        const auto& c=trace.candidates[i];
        out<<"  #"<<i+1<<" tier="<<c.openingTier<<" close="<<Position(c.closed)
           <<" open="<<Position(c.opened)<<" : "<<c.result;
        if(c.qualityScore) {
            out<<" score=[";
            for(std::size_t j=0;j<c.qualityScore->size();++j)
                out<<(j?",":"")<<(*c.qualityScore)[j];
            out<<"]";
        }
        if(c.selected)out<<" SELECTED";
        out<<'\n';
    }
    if(strategy==ShiftStrategy::Quality)
        out<<"Score order: off decision path, positive dead-end delta, cycle loss, "
              "signed dead-end delta, negative cycle delta, junction loss, "
              "absolute start-path delta, close-to-branch distance, "
              "opening behind movement, opening tier, close-to-player distance. "
              "Lowest tuple wins; enumeration breaks ties.\n";
}
struct Scenario {
    MisstepDetector detector; MisstepConfirmed event; MazePosition player;
    std::optional<MazePosition> previous; std::vector<MazePosition> movement;
};
std::optional<Scenario> FindEvent(const Maze& maze,const MisstepDetector& detector,
                                  MazePosition player,int& examined,std::string& reason) {
    const auto route=detector.validRoute();
    if(route.empty()){reason="no player-to-exit reference route";return {};}
    int junctions=0,branches=0,eligible=0;
    for(std::size_t i=1;i+1<route.size();++i) {
        auto junction=route[i]; int degree=0;
        for(auto d:kDirections)degree+=maze.isWalkable(junction.x+d.x,junction.y+d.y);
        if(degree<3)continue; ++junctions;
        for(auto d:kDirections) {
            MazePosition branch{junction.x+d.x,junction.y+d.y};
            if(!maze.isWalkable(branch.x,branch.y)||branch==route[i-1]||branch==route[i+1]||
               detector.distanceFromValidRoute(branch)==0)continue;
            ++branches;
            const auto approach=FindShortestPath(maze,player,junction);
            if(approach.empty())continue;
            std::vector<int> parent(std::size_t(maze.width())*maze.height(),-1);
            std::deque<MazePosition> q{branch}; parent[Index(maze,branch)]=int(Index(maze,junction));
            while(!q.empty()) {
                const auto end=q.front();q.pop_front();++examined;
                std::vector<MazePosition> wrong;
                for(auto p=end;;) {wrong.push_back(p);if(p==branch)break;
                    int back=parent[Index(maze,p)];p={back%maze.width(),back/maze.width()};}
                std::reverse(wrong.begin(),wrong.end());
                MisstepDetector trial=detector; MazePosition previous=player; bool legal=true;
                std::vector<MazePosition> movement{player};
                for(std::size_t j=1;j<approach.size();++j) {
                    if(Distance(previous,approach[j])!=1||trial.update(approach[j],0.0)) {legal=false;break;}
                    previous=approach[j];movement.push_back(previous);
                }
                if(legal)for(auto p:wrong) {
                    if(Distance(previous,p)!=1||trial.update(p,0.0)) {legal=false;break;}
                    previous=p;movement.push_back(previous);
                }
                if(legal&&trial.confirmationActive()) {
                    ++eligible;
                    auto event=trial.update(end,trial.confirmationTime());
                    if(!event)event=trial.update(end,trial.confirmationTime());
                    if(event) {
                        const auto prev=trial.previousCell();
                        return Scenario{std::move(trial),*event,end,prev,std::move(movement)};
                    }
                }
                for(auto offset:kDirections) {
                    MazePosition next{end.x+offset.x,end.y+offset.y};
                    if(!maze.isWalkable(next.x,next.y)||detector.distanceFromValidRoute(next)<=0||
                       parent[Index(maze,next)]>=0)continue;
                    parent[Index(maze,next)]=int(Index(maze,end));q.push_back(next);
                }
            }
        }
    }
    reason="no confirmable scenario: junctions="+std::to_string(junctions)+
           " branches="+std::to_string(branches)+" grace-eligible="+std::to_string(eligible)+
           " suppression="+detector.suppressionReason();
    return {};
}

class Lab {
public:
    Lab(int w,int h,std::uint64_t seed,ShiftStrategy strategy,std::optional<MazePosition> enemy)
        :maze_(w,h),shift_(maze_,strategy),strategy_(strategy),enemy_(enemy) {
        std::filesystem::create_directories("lab_output");NewRun(seed);
    }
    void NewRun(std::uint64_t seed) {
        maze_.generate(seed);shift_.reset();player_=maze_.start();detector_.reset(maze_,player_);attempt_=0;
        if(enemy_&&!maze_.isWalkable(enemy_->x,enemy_->y))
            throw std::invalid_argument("enemy cell is not walkable for this seed");
        original_=maze_.toBinaryMatrix();
        Save("lab_output/initial_matrix.txt",original_);
        Save("lab_output/current_matrix.txt",original_);
        Save("lab_output/events.csv","seed,width,height,strategy,enemy_x,enemy_y,attempt,revision,result,player_x,player_y,previous_x,previous_y,junction_x,junction_y,branch_x,branch_y,depth,detection_reason,grace_seconds,movement_cells,shift_reason,closed_x,closed_y,opened_x,opened_y,candidate_pairs,rejected_pairs,topology_rejections\n");
        std::ostringstream out;
        out<<"Seed: "<<seed<<" Size: "<<maze_.width()<<'x'<<maze_.height()
           <<" Start: "<<Position(maze_.start())<<" Exit: "<<Position(maze_.exit())
           <<" Generation attempts: "<<maze_.validate().metrics.generationAttempts
           <<" Enemy: "<<(enemy_?Position(enemy_):"none modeled")
           <<"\nORIGINAL MATRIX (grid[y][x]):\n"<<original_;
        PrintMetrics(out,Measure(maze_,player_));
        Save("lab_output/analysis.txt",out.str());std::cout<<out.str();
    }
    void Matrix() const {std::cout<<"CURRENT MATRIX:\n"<<maze_.toBinaryMatrix();}
    std::uint64_t seed() const{return maze_.seed();}
    void Enter() {
        ++attempt_;
        if(detector_.cooldownActive())detector_.update(player_,detector_.cooldownRemaining());
        const auto before=maze_;
        int examined=0;std::string reason;
        auto scenario=FindEvent(maze_,detector_,player_,examined,reason);
        if(!scenario) {
            std::ostringstream out;out<<"SHIFT_FAILED #"<<attempt_<<" seed="<<maze_.seed()
                <<" revision="<<shift_.topologyRevision()<<" examined="<<examined
                <<" reason="<<reason<<'\n';Report(out.str());Event("NO_EVENT",{}, {},reason);return;
        }
        player_=scenario->player;detector_=std::move(scenario->detector);
        const auto old=Measure(maze_,player_);
        const auto event=scenario->event;
        ShiftContext ctx;ctx.playerCell=player_;ctx.previousCell=scenario->previous;
        ctx.cellSize=3.0f;ctx.playerRadius=0.64f;
        ctx.playerWorldX=(player_.x-(maze_.width()-1)*0.5f)*ctx.cellSize;
        ctx.playerWorldZ=(player_.y-(maze_.height()-1)*0.5f)*ctx.cellSize;
        ctx.enemyCell=enemy_;
        if(enemy_) {
            ctx.enemyWorldX=(enemy_->x-(maze_.width()-1)*0.5f)*ctx.cellSize;
            ctx.enemyWorldZ=(enemy_->y-(maze_.height()-1)*0.5f)*ctx.cellSize;
            ctx.enemyRadius=0.4f;
        }
        std::ostringstream out;
        out<<"\nEVENT CONTEXT\nSeed: "<<maze_.seed()<<" Attempt: "<<attempt_
           <<" Revision before: "<<shift_.topologyRevision()
           <<"\nPlayer: "<<Position(player_)<<" Previous: "<<Position(ctx.previousCell)
           <<" Junction: "<<Position(event.junction)<<" Branch: "<<Position(event.wrongBranch)
           <<"\nWrong depth: "<<event.wrongRouteDepth<<" Reason: "
           <<(event.reason==MisstepReason::DeadEnd?"dead end":"normal")
           <<" Grace: "<<event.elapsed<<"s Cooldown: "<<detector_.cooldownRemaining()
           <<"/"<<detector_.cooldownDuration()<<"s Strategy: "
           <<(strategy_==ShiftStrategy::Original?"ORIGINAL":"QUALITY")
           <<" Enemy: "<<(enemy_?Position(enemy_):"none modeled")
           <<"\nLegal movement trace: ";
        for(auto p:scenario->movement)out<<Position(p)<<' ';
        out<<'\n';
        const auto revision=shift_.topologyRevision();
        ShiftTrace trace;
        const auto result=shift_.attempt(event,ctx,&trace);
        out<<"Candidate pairs: "<<result.candidatePairsTried<<" rejected: "
           <<result.candidatePairsRejected<<" topology rejected: "<<result.topologyRejections<<'\n';
        PrintTrace(out,trace,strategy_);
        if(!result.success) {
            if(maze_.toBinaryMatrix()!=before.toBinaryMatrix()||shift_.topologyRevision()!=revision)
                throw std::runtime_error("failed SHIFT mutated topology");
            out<<"SHIFT_FAILED reason: "<<result.reason<<'\n';Report(out.str());
            Event("SHIFT_FAILED",event,result,result.reason,&scenario->movement);return;
        }
        detector_.recalculatePath(maze_,player_,shift_.topologyRevision());
        auto now=Measure(maze_,player_);int changed=0,closed=0,opened=0;
        for(int y=0;y<maze_.height();++y)for(int x=0;x<maze_.width();++x) {
            int a=before.cell(x,y),b=maze_.cell(x,y);
            changed+=a!=b;closed+=a==1&&b==0;opened+=a==0&&b==1;
        }
        if(changed!=2||closed!=1||opened!=1||!maze_.validate().ok()||
           now.components!=1||now.playerExit<0||shift_.topologyRevision()!=revision+1)
            throw std::runtime_error("SHIFT invariant failed");
        Save("lab_output/current_matrix.txt",maze_.toBinaryMatrix());
        out<<"SELECTED CHANGES\nClosed: "<<Position(result.closedCell)<<" [1 -> 0] distance "
           <<Distance(player_,result.closedCell)<<"\nOpened: "<<Position(result.openedCell)
           <<" [0 -> 1] distance "<<Distance(player_,result.openedCell)
           <<" opening tier "<<result.openDistance<<"\nValidation: OK Revision: "
           <<result.topologyRevision<<"\nWHY THIS PAIR? "
           <<(strategy_==ShiftStrategy::Original?"First accepted pair in production enumeration order.":
              "Minimum lexicographic QUALITY score in first successful opening tier.")
           <<" Decision path closure: "<<(result.closeOnDecisionPath?"yes":"no")
           <<" branch distance: "<<result.closeToWrongBranch
           <<" route length: "<<result.oldPathLength<<" -> "<<result.newPathLength<<'\n'
           <<"Exact cell changes: "<<changed<<" (closed "<<closed<<", opened "<<opened<<")\n";
        PrintMetrics(out,old,&now);
        out<<"ORIGINAL MATRIX:\n"<<original_<<"CURRENT MATRIX:\n"<<maze_.toBinaryMatrix()
           <<"DIFF (X closure, O opening, S start, E exit, P player):\n"
           <<Marked(maze_,player_,result.closedCell,result.openedCell);
        Report(out.str());Event("SHIFT_SUCCESS",event,result,result.reason,&scenario->movement);
    }
private:
    void Report(const std::string& text) {
        std::cout<<text;std::ofstream out("lab_output/analysis.txt",std::ios::app);
        if(!out||!(out<<text))throw std::runtime_error("analysis write failed");
    }
    void Event(const std::string& kind,const MisstepConfirmed& e,const ShiftOutcome& r,
               const std::string& reason,const std::vector<MazePosition>* movement=nullptr) {
        std::ofstream out("lab_output/events.csv",std::ios::app);
        if(!out)throw std::runtime_error("events write failed");
        out<<maze_.seed()<<','<<maze_.width()<<','<<maze_.height()<<','
           <<(strategy_==ShiftStrategy::Original?"ORIGINAL":"QUALITY")<<',';
        if(enemy_)out<<enemy_->x<<','<<enemy_->y; else out<<',';
        out<<','<<attempt_<<','<<shift_.topologyRevision()<<','<<kind<<','
           <<player_.x<<','<<player_.y<<',';
        if(detector_.previousCell())out<<detector_.previousCell()->x<<','<<detector_.previousCell()->y;
        else out<<',';
        out<<','<<e.junction.x<<','<<e.junction.y<<','<<e.wrongBranch.x<<','<<e.wrongBranch.y
           <<','<<e.wrongRouteDepth<<','
           <<(e.reason==MisstepReason::DeadEnd?"dead end":"normal")<<','<<e.elapsed<<",\"";
        if(movement)for(auto p:*movement)out<<p.x<<':'<<p.y<<'|';
        out<<"\",\""<<reason<<"\","<<r.closedCell.x<<','<<r.closedCell.y
           <<','<<r.openedCell.x<<','<<r.openedCell.y<<','<<r.candidatePairsTried<<','
           <<r.candidatePairsRejected<<','<<r.topologyRejections<<'\n';
    }
    Maze maze_;MisstepDetector detector_;ShiftSystem shift_;ShiftStrategy strategy_;
    std::optional<MazePosition> enemy_;MazePosition player_{};std::string original_;
    std::size_t attempt_=0;
};

bool SelfTest() {
    int validated=0;
    for(const auto [w,h]:std::array<std::pair<int,int>,4>{{{11,11},{15,13},{31,25},{32,24}}}) {
        for(std::uint64_t seed=0;seed<150;++seed) {
            Maze a(w,h),b(w,h);a.generate(seed);b.generate(seed);
            if(!a.validate().ok()||a.toBinaryMatrix()!=b.toBinaryMatrix()||
               a.exit()!=b.exit()||
               a.validate().metrics.shortestPathLength!=b.validate().metrics.shortestPathLength)
                throw std::runtime_error("determinism/validation self-test failed");
            ++validated;
        }
    }
    const auto replay=[] {
        Maze maze(31,25);maze.generate(12622638950133811360ULL);
        MisstepDetector detector;detector.reset(maze,maze.start());
        ShiftSystem shift(maze);MazePosition player=maze.start();
        std::vector<std::string> snapshots{maze.toBinaryMatrix()};
        for(int i=0;i<3;++i) {
            if(detector.cooldownActive())detector.update(player,detector.cooldownRemaining());
            int examined=0;std::string reason;
            auto scenario=FindEvent(maze,detector,player,examined,reason);
            if(!scenario)throw std::runtime_error("no self-test event: "+reason);
            player=scenario->player;detector=std::move(scenario->detector);
            ShiftContext context;context.playerCell=player;
            context.previousCell=scenario->previous;
            context.playerWorldX=(player.x-(maze.width()-1)*0.5f)*3.0f;
            context.playerWorldZ=(player.y-(maze.height()-1)*0.5f)*3.0f;
            const auto before=maze;const auto revision=shift.topologyRevision();
            ShiftTrace trace;
            const auto result=shift.attempt(scenario->event,context,&trace);
            if(!result.success||trace.candidates.size()!=result.candidatePairsTried||
               std::count_if(trace.candidates.begin(),trace.candidates.end(),
                             [](const auto& c){return c.selected;})!=1)
                throw std::runtime_error("real SHIFT/trace self-test failed");
            int differences=0,closures=0,openings=0;
            for(int y=0;y<maze.height();++y)for(int x=0;x<maze.width();++x) {
                const int old=before.cell(x,y),now=maze.cell(x,y);
                differences+=old!=now;closures+=old==1&&now==0;openings+=old==0&&now==1;
            }
            const auto metric=Measure(maze,player);
            if(differences!=2||closures!=1||openings!=1||
               metric.components!=1||metric.playerExit<0||
               !maze.validate().ok()||shift.topologyRevision()!=revision+1)
                throw std::runtime_error("atomic SHIFT self-test failed");
            snapshots.push_back(maze.toBinaryMatrix());
            const auto failed=shift.attempt(scenario->event,context,&trace);
            if(failed.success||shift.topologyRevision()!=revision+1||
               maze.toBinaryMatrix()!=snapshots.back())
                throw std::runtime_error("failed SHIFT mutation self-test failed");
            detector.recalculatePath(maze,player,shift.topologyRevision());
        }
        return snapshots;
    };
    if(replay()!=replay())throw std::runtime_error("SHIFT replay mismatch");
    std::cout<<"PASS: lab self-test, "<<validated
             <<" generated mazes, 3 cumulative real SHIFTs, atomic failure, deterministic replay.\n";
    return true;
}
}

int main(int argc,char** argv) {
    try {
        int width=31,height=25;std::optional<std::uint64_t> seed;
        std::optional<MazePosition> enemy;ShiftStrategy strategy=ShiftStrategy::Original;
        for(int i=1;i<argc;++i) {
            std::string key=argv[i];
            if(key=="--help") {
                std::cout<<"misstep_maze_lab [--seed UINT64] [--width ODD] [--height ODD] [--strategy ORIGINAL|QUALITY] [--enemy-cell X,Y] [--self-test]\nENTER: SHIFT attempt; R: new seed; T: same seed; M: current matrix; Q: quit\n";
                return 0;
            }
            if(key=="--self-test")return SelfTest()?0:1;
            if(++i>=argc)throw std::invalid_argument("missing value for "+key);
            std::string value=argv[i];
            if(key=="--seed")seed=Number(value);
            else if(key=="--width")width=Dimension(value);
            else if(key=="--height")height=Dimension(value);
            else if(key=="--strategy") {
                if(value=="ORIGINAL")strategy=ShiftStrategy::Original;
                else if(value=="QUALITY")strategy=ShiftStrategy::Quality;
                else throw std::invalid_argument("unknown strategy");
            } else if(key=="--enemy-cell") {
                auto comma=value.find(',');if(comma==std::string::npos)throw std::invalid_argument("enemy cell must be X,Y");
                enemy=MazePosition{Dimension(value.substr(0,comma)),Dimension(value.substr(comma+1))};
            } else throw std::invalid_argument("unknown argument: "+key);
        }
        if(width<3||height<3||width%2==0||height%2==0)
            throw std::invalid_argument("dimensions must be odd and >= 3");
        Lab lab(width,height,seed.value_or(RandomSeed()),strategy,enemy);
        std::string command;
        while(std::cout<<"[ENTER/R/T/M/Q] > "&&std::getline(std::cin,command)) {
            if(command.empty())lab.Enter();
            else if(command=="R"||command=="r") {
                std::uint64_t next; do {next=RandomSeed();} while(next==lab.seed());
                lab.NewRun(next);
            }
            else if(command=="T"||command=="t")lab.NewRun(lab.seed());
            else if(command=="M"||command=="m")lab.Matrix();
            else if(command=="Q"||command=="q")break;
            else std::cout<<"Unknown command\n";
        }
    }catch(const std::exception& e){std::cerr<<"maze lab error: "<<e.what()<<'\n';return 1;}
}
