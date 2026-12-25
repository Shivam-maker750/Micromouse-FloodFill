// Host simulation of the exact planner used by the sketch.
#include "FloodFill.h"
#include <cassert>
#include <iostream>
#include <random>
#include <vector>
using Cell=FloodFill::Cell;

void carve(FloodFill &truth,Cell c,bool visited[8][8],std::mt19937 &rng) {
    visited[c.x][c.y]=true;
    int dirs[]={0,1,2,3};
    for(int i=3;i>0;--i) { int j=int(rng()%unsigned(i+1)); int t=dirs[i];dirs[i]=dirs[j];dirs[j]=t; }
    for(int d:dirs) {
        Cell n=FloodFill::neighbor(c,d);
        if(FloodFill::inside(n) && !visited[n.x][n.y]) {
            truth.setWall(c,d,false); carve(truth,n,visited,rng);
        }
    }
}
FloodFill makeMaze(unsigned seed) {
    FloodFill truth;
    for(int x=0;x<8;++x) for(int y=0;y<8;++y)
        for(int d=0;d<4;++d) truth.setWall({x,y},d);
    bool visited[8][8]={}; std::mt19937 rng(seed);
    carve(truth,{0,0},visited,rng);
    return truth;
}
std::vector<Cell> solve(FloodFill &truth) {
    FloodFill known; Cell p={0,0}, goal={3,3}; int dir=0;
    std::vector<Cell> route={p};
    for(int step=0;step<4096;++step) {
        if(p.x==goal.x && p.y==goal.y) return route;
        const int relative[]={0,3,1}; // front,left,right; rear was traversed
        for(int r:relative) { int d=(dir+r)%4; if(truth.blocked(p,d)) known.setWall(p,d); }
        // The initial rear is the south boundary.
        known.recompute(goal);
        int next=known.nextDirection(p,dir);
        assert(next>=0 && !truth.blocked(p,next));
        p=FloodFill::neighbor(p,next); dir=next;
        assert(FloodFill::inside(p)); route.push_back(p);
    }
    assert(false && "did not converge"); return route;
}
int main() {
    FloodFill grid;
    grid.recompute({3,3});
    assert(grid.distance({0,0})==6 && grid.nextDirection({3,3},0)==-1);
    assert(grid.blocked({0,0},FloodFill::South));
    grid.setWall({0,0},FloodFill::North);
    assert(grid.blocked({0,1},FloodFill::South));
    grid.setWall({0,0},FloodFill::East);
    grid.recompute({3,3});
    assert(grid.distance({0,0})==FloodFill::INF && grid.nextDirection({0,0},0)==-1);
    grid.setWall({0,0},FloodFill::East,false);
    grid.recompute({3,3}); assert(grid.distance({0,0})==6);
    std::cerr << "PASS: open grid, goal stop, boundary, mirrored walls, unreachable and replan\n";

    unsigned longest=0;
    for(unsigned seed=1;seed<=200;++seed){
        FloodFill maze=makeMaze(seed);
        auto route=solve(maze);
        if(route.size()>longest) longest=unsigned(route.size());
    }
    std::cerr << "PASS: 200/200 generated connected mazes reached the goal with no wall crossings\n";
    std::cerr << "Longest explored route: " << longest-1 << " moves\n";

    FloodFill demo=makeMaze(4); auto route=solve(demo);
    // Output machine-readable walls and actual navigation trace for the diagram.
    for(int x=0;x<8;++x) for(int y=0;y<8;++y) for(int d=0;d<4;++d)
        if(demo.blocked({x,y},d)) std::cout<<"W "<<x<<" "<<y<<" "<<d<<"\n";
    for(Cell p:route) std::cout<<"P "<<p.x<<" "<<p.y<<"\n";
}
