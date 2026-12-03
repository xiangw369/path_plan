#include "Astar_searcher.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>

using namespace std;
using namespace Eigen;

namespace {
rclcpp::Logger logger()
{
    return rclcpp::get_logger("astar_searcher");
}
}  // namespace

void AstarPathFinder::initGridMap(double _resolution, Vector3d global_xyz_l, Vector3d global_xyz_u, int max_x_id, int max_y_id, int max_z_id)
{   
    gl_xl = global_xyz_l(0);
    gl_yl = global_xyz_l(1);
    gl_zl = global_xyz_l(2);

    gl_xu = global_xyz_u(0);
    gl_yu = global_xyz_u(1);
    gl_zu = global_xyz_u(2);
    
    GLX_SIZE = max_x_id;
    GLY_SIZE = max_y_id;
    GLZ_SIZE = max_z_id;
    GLYZ_SIZE  = GLY_SIZE * GLZ_SIZE;
    GLXYZ_SIZE = GLX_SIZE * GLYZ_SIZE;

    resolution = _resolution;
    inv_resolution = 1.0 / _resolution;    

    data = new uint8_t[GLXYZ_SIZE];
    memset(data, 0, GLXYZ_SIZE * sizeof(uint8_t));
    
    GridNodeMap = new GridNodePtr ** [GLX_SIZE];
    for(int i = 0; i < GLX_SIZE; i++){
        GridNodeMap[i] = new GridNodePtr * [GLY_SIZE];
        for(int j = 0; j < GLY_SIZE; j++){
            GridNodeMap[i][j] = new GridNodePtr [GLZ_SIZE];
            for( int k = 0; k < GLZ_SIZE;k++){
                Vector3i tmpIdx(i,j,k);
                Vector3d pos = gridIndex2coord(tmpIdx);
                GridNodeMap[i][j][k] = new GridNode(tmpIdx, pos);
            }
        }
    }
}

void AstarPathFinder::resetGrid(GridNodePtr ptr)
{
    ptr->id = 0;
    ptr->cameFrom = NULL;
    ptr->gScore = inf;
    ptr->fScore = inf;
}

void AstarPathFinder::resetUsedGrids()
{   
    for(int i=0; i < GLX_SIZE ; i++)
        for(int j=0; j < GLY_SIZE ; j++)
            for(int k=0; k < GLZ_SIZE ; k++)
                resetGrid(GridNodeMap[i][j][k]);
}

void AstarPathFinder::setObs(const double coord_x, const double coord_y, const double coord_z)
{   
    if( coord_x < gl_xl  || coord_y < gl_yl  || coord_z <  gl_zl || 
        coord_x >= gl_xu || coord_y >= gl_yu || coord_z >= gl_zu )
        return;

    int idx_x = static_cast<int>( (coord_x - gl_xl) * inv_resolution);
    int idx_y = static_cast<int>( (coord_y - gl_yl) * inv_resolution);
    int idx_z = static_cast<int>( (coord_z - gl_zl) * inv_resolution);      

    data[idx_x * GLYZ_SIZE + idx_y * GLZ_SIZE + idx_z] = 1;
}

vector<Vector3d> AstarPathFinder::getVisitedNodes()
{   
    vector<Vector3d> visited_nodes;
    for(int i = 0; i < GLX_SIZE; i++)
        for(int j = 0; j < GLY_SIZE; j++)
            for(int k = 0; k < GLZ_SIZE; k++){   
                //if(GridNodeMap[i][j][k]->id != 0) // visualize all nodes in open and close list
                if(GridNodeMap[i][j][k]->id == -1)  // visualize nodes in close list only
                    visited_nodes.push_back(GridNodeMap[i][j][k]->coord);
            }

    RCLCPP_WARN(logger(), "visited_nodes size : %d", (int)visited_nodes.size());
    return visited_nodes;
}

Vector3d AstarPathFinder::gridIndex2coord(const Vector3i & index) 
{
    Vector3d pt;

    pt(0) = ((double)index(0) + 0.5) * resolution + gl_xl;
    pt(1) = ((double)index(1) + 0.5) * resolution + gl_yl;
    pt(2) = ((double)index(2) + 0.5) * resolution + gl_zl;

    return pt;
}

Vector3i AstarPathFinder::coord2gridIndex(const Vector3d & pt) 
{
    Vector3i idx;
    idx <<  min( max( int( (pt(0) - gl_xl) * inv_resolution), 0), GLX_SIZE - 1),
            min( max( int( (pt(1) - gl_yl) * inv_resolution), 0), GLY_SIZE - 1),
            min( max( int( (pt(2) - gl_zl) * inv_resolution), 0), GLZ_SIZE - 1);                  
  
    return idx;
}

Eigen::Vector3d AstarPathFinder::coordRounding(const Eigen::Vector3d & coord)
{
    return gridIndex2coord(coord2gridIndex(coord));
}

inline bool AstarPathFinder::isOccupied(const Eigen::Vector3i & index) const
{
    return isOccupied(index(0), index(1), index(2));
}

inline bool AstarPathFinder::isFree(const Eigen::Vector3i & index) const
{
    return isFree(index(0), index(1), index(2));
}

inline bool AstarPathFinder::isOccupied(const int & idx_x, const int & idx_y, const int & idx_z) const 
{
    return  (idx_x >= 0 && idx_x < GLX_SIZE && idx_y >= 0 && idx_y < GLY_SIZE && idx_z >= 0 && idx_z < GLZ_SIZE && 
            (data[idx_x * GLYZ_SIZE + idx_y * GLZ_SIZE + idx_z] == 1));
}

inline bool AstarPathFinder::isFree(const int & idx_x, const int & idx_y, const int & idx_z) const 
{
    return (idx_x >= 0 && idx_x < GLX_SIZE && idx_y >= 0 && idx_y < GLY_SIZE && idx_z >= 0 && idx_z < GLZ_SIZE && 
           (data[idx_x * GLYZ_SIZE + idx_y * GLZ_SIZE + idx_z] < 1));
}

inline void AstarPathFinder::AstarGetSucc(GridNodePtr currentPtr, vector<GridNodePtr> & neighborPtrSets, vector<double> & edgeCostSets)
{   
    neighborPtrSets.clear();
    edgeCostSets.clear();
    /*
    *
    STEP 4: finish AstarPathFinder::AstarGetSucc yourself 
    please write your code below
    *
    *
    */

    // 遍历当前节点 3x3x3 邻域里的 26 个邻居（去掉自身 (0,0,0)）。
    // 栅格坐标下每个方向步长都是 1，所以欧氏边长就是 sqrt(dx^2+dy^2+dz^2)，
    // 即面邻居 1、棱邻居 sqrt(2)、角邻居 sqrt(3)。
    for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
            for (int dz = -1; dz <= 1; ++dz) {
                if (dx == 0 && dy == 0 && dz == 0)
                    continue;

                Vector3i neighborIdx = currentPtr->index + Vector3i(dx, dy, dz);

                // isFree() 内部已处理越界：越界返回 false，正好跳过地图外的邻居。
                if (!isFree(neighborIdx))
                    continue;

                GridNodePtr neighborPtr = GridNodeMap[neighborIdx(0)][neighborIdx(1)][neighborIdx(2)];

                neighborPtrSets.push_back(neighborPtr);
                edgeCostSets.push_back(std::sqrt(static_cast<double>(dx * dx + dy * dy + dz * dz)));
            }
        }
    }
}

double AstarPathFinder::getHeu(GridNodePtr node1, GridNodePtr node2)
{
    /* 
    choose possible heuristic function you want
    Manhattan, Euclidean, Diagonal, or 0 (Dijkstra)
    Remember tie_breaker learned in lecture, add it here ?
    *
    *
    *
    STEP 1: finish the AstarPathFinder::getHeu , which is the heuristic function
    please write your code below
    *
    *
    */

    // 启发式函数可在这里切换（作业 Part 4 要求对比不同启发式的影响）：
    //   MANHATTAN : L1 范数，只能走 6 连通时才严格可采纳
    //   EUCLIDEAN : L2 范数，26 连通下可采纳
    //   DIAGONAL  : 对角启发式，介于两者之间
    //   DIJKSTRA  : 恒为 0，退化成 Dijkstra
    // 注意：gScore / edgeCost 都是以「栅格个数」为单位（不是米），
    // 所以启发式也必须用 index 的差值，否则和 g 的量纲不一致会算错。
    enum HeuristicType { MANHATTAN, EUCLIDEAN, DIAGONAL, DIJKSTRA };

    const HeuristicType heuristic_type = EUCLIDEAN;  // <== 改这里切换启发式

    // tie_breaker：对 f 值极小的扰动，打破 f 相等的平局，减少无谓扩展。
    // 取值经验上 1+1/1000 足够小，几乎不影响最优性，却明显减少扩展节点数。
    const bool use_tie_breaker = true;
    const double tie_breaker = 1.0 + 1.0 / 1000.0;

    Vector3i diff = node1->index - node2->index;
    double dx = std::fabs(static_cast<double>(diff(0)));
    double dy = std::fabs(static_cast<double>(diff(1)));
    double dz = std::fabs(static_cast<double>(diff(2)));

    double h = 0.0;
    switch (heuristic_type) {
        case MANHATTAN:
            h = dx + dy + dz;
            break;
        case EUCLIDEAN:
            h = std::sqrt(dx * dx + dy * dy + dz * dz);
            break;
        case DIAGONAL: {
            // 先尽量走对角，再补直线：min*3 的项 -> (0,0,0) 到 (n,n,n) 恰为 3n... 
            // 这里用标准的 diagonal 形式：max + (sqrt(2)-1)*mid + (sqrt(3)-sqrt(2))*min
            double hi = std::max(dx, std::max(dy, dz));
            double lo = std::min(dx, std::min(dy, dz));
            double mid = dx + dy + dz - hi - lo;
            h = hi + (std::sqrt(2.0) - 1.0) * mid + (std::sqrt(3.0) - std::sqrt(2.0)) * lo;
            break;
        }
        case DIJKSTRA:
        default:
            h = 0.0;
            break;
    }

    if (use_tie_breaker)
        h *= tie_breaker;

    return h;
}

void AstarPathFinder::AstarGraphSearch(Vector3d start_pt, Vector3d end_pt)
{   
    auto time_1 = std::chrono::steady_clock::now();

    //index of start_point and end_point
    Vector3i start_idx = coord2gridIndex(start_pt);
    Vector3i end_idx   = coord2gridIndex(end_pt);
    goalIdx = end_idx;

    //position of start_point and end_point
    start_pt = gridIndex2coord(start_idx);
    end_pt   = gridIndex2coord(end_idx);

    //Initialize the pointers of struct GridNode which represent start node and goal node
    GridNodePtr startPtr = new GridNode(start_idx, start_pt);
    GridNodePtr endPtr   = new GridNode(end_idx,   end_pt);

    //openSet is the open_list implemented through multimap in STL library
    openSet.clear();
    // currentPtr represents the node with lowest f(n) in the open_list
    GridNodePtr currentPtr  = NULL;
    GridNodePtr neighborPtr = NULL;

    //put start node in open set
    startPtr -> gScore = 0;
    startPtr -> fScore = getHeu(startPtr,endPtr);   
    //STEP 1: finish the AstarPathFinder::getHeu , which is the heuristic function
    startPtr -> id = 1; 
    startPtr -> coord = start_pt;
    openSet.insert( make_pair(startPtr -> fScore, startPtr) );
    /*
    *
    STEP 2 :  some else preparatory works which should be done before while loop
    please write your code below
    *
    *
    */

    // 关键准备工作：上面 new 出来的 startPtr 只是临时对象，不在 GridNodeMap 里。
    // 如果把它当作起点，会出现两个问题：
    //   1) AstarGetSucc 从 map 里取出的邻居 gScore 一直是初值，永远不更新；
    //   2) getPath() 沿 cameFrom 回溯时拿不到这条链。
    // 因此起点必须直接使用 map 中的常驻节点。
    openSet.clear();   // 丢掉上面插入的临时对象

    GridNodePtr startMapPtr = GridNodeMap[start_idx(0)][start_idx(1)][start_idx(2)];
    startMapPtr->gScore   = 0;
    startMapPtr->fScore   = getHeu(startMapPtr, endPtr);
    startMapPtr->id       = 1;                 // 1 -> 在 open set 中
    startMapPtr->cameFrom = NULL;
    startMapPtr->coord    = start_pt;
    startMapPtr->nodeMapIt =
        openSet.insert(make_pair(startMapPtr->fScore, startMapPtr));

    delete startPtr;               // 临时起点已用不到
    startPtr = startMapPtr;

    // 每轮开始前清空上次搜索结果，避免搜索失败时 getPath() 拿到陈旧路径。
    terminatePtr = NULL;

    vector<GridNodePtr> neighborPtrSets;
    vector<double> edgeCostSets;

    // this is the main loop
    while ( !openSet.empty() ){
        /*
        *
        *
        step 3: Remove the node with lowest cost function from open set to closed set
        please write your code below
        
        IMPORTANT NOTE!!!
        This part you should use the C++ STL: multimap, more details can be find in Homework description
        *
        *
        */

        // multimap 已按 key（fScore）升序排列，所以 begin() 就是 f 最小的节点。
        currentPtr = openSet.begin()->second;

        // 从 open set 移除，并标记为 closed set（id = -1）。
        openSet.erase(openSet.begin());
        currentPtr->id = -1;

        // if the current node is the goal 
        if( currentPtr->index == goalIdx ){
            auto time_2 = std::chrono::steady_clock::now();
            terminatePtr = currentPtr;
            RCLCPP_WARN(logger(), "[A*]{sucess}  Time in A*  is %f ms, path cost if %f m",
                        std::chrono::duration<double, std::milli>(time_2 - time_1).count(),
                        currentPtr->gScore * resolution );
            delete endPtr;   // 仅用于计算启发式，搜索结束即回收
            return;
        }
        //get the succetion
        AstarGetSucc(currentPtr, neighborPtrSets, edgeCostSets);  //STEP 4: finish AstarPathFinder::AstarGetSucc yourself     

        /*
        *
        *
        STEP 5:  For all unexpanded neigbors "m" of node "n", please finish this for loop
        please write your code below
        *        
        */         
        for(int i = 0; i < (int)neighborPtrSets.size(); i++){
            /*
            *
            *
            Judge if the neigbors have been expanded
            please write your code below
            
            IMPORTANT NOTE!!!
            neighborPtrSets[i]->id = -1 : unexpanded
            neighborPtrSets[i]->id = 1 : expanded, equal to this node is in close set
            *        
            */

            // 注意：原模板这里漏了取下标（写成 neighborPtr 而非 neighborPtrSets[i]），
            // 会把未初始化的指针拿去判空，属于必须修正的 bug。
            neighborPtr = neighborPtrSets[i];
            double tentative_gScore = currentPtr->gScore + edgeCostSets[i];

            if(neighborPtr -> id != 1){ //discover a new node, which is not in the closed set and open set
                /*
                *
                *
                STEP 6:  As for a new node, do what you need do ,and then put neighbor in open set and record it
                please write your code below
                *        
                */

                // id == 0（从未访问过）才当作「新节点」。
                // id == -1 表示已在 closed set 中，属于下面的 else 分支。
                if (neighborPtr->id == 0) {
                    neighborPtr->cameFrom = currentPtr;
                    neighborPtr->gScore   = tentative_gScore;
                    neighborPtr->fScore   = tentative_gScore + getHeu(neighborPtr, endPtr);
                    neighborPtr->id       = 1;   // 1 -> 放入 open set 中

                    neighborPtr->nodeMapIt =
                        openSet.insert(make_pair(neighborPtr->fScore, neighborPtr));
                }
                continue;
            }
            else if(tentative_gScore < neighborPtr->gScore){ //this node is in open set and need to judge if it needs to update, the "0" should be deleted when you are coding
                /*
                *
                *
                STEP 7:  As for a node in open set, update it , maintain the openset ,and then put neighbor in open set and record it
                please write your code below
                *        
                */

                // 找到了一条更短的路径：更新 g/f，并在 open set 中重新排序。
                neighborPtr->cameFrom = currentPtr;
                neighborPtr->gScore   = tentative_gScore;
                neighborPtr->fScore   = tentative_gScore + getHeu(neighborPtr, endPtr);

                // multimap 的 key 是 fScore，改值后必须「先删旧项、再插新项」，
                // 否则排序失效（这也是模板里记录 nodeMapIt 的原因）。
                openSet.erase(neighborPtr->nodeMapIt);
                neighborPtr->nodeMapIt =
                    openSet.insert(make_pair(neighborPtr->fScore, neighborPtr));

                continue;
            }
            else{//this node is in closed set
                /*
                *
                please write your code below
                *        
                */

                // 既不在 open set 里、代价又不更优：这一轮对它可以不做任何操作。
                // （严格的说法是：在欧氏/对角启发式下可以安全丢弃，
                //   因为启发式可采纳，closed 节点的 g 已是最优。）
                continue;
            }
        }      
    }
    //if search fails
    delete endPtr;
    auto time_2 = std::chrono::steady_clock::now();
    double elapsed = std::chrono::duration<double>(time_2 - time_1).count();
    if(elapsed > 0.1)
        RCLCPP_WARN(logger(), "Time consume in Astar path finding is %f", elapsed);
}


vector<Vector3d> AstarPathFinder::getPath() 
{   
    vector<Vector3d> path;
    vector<GridNodePtr> gridPath;
    /*
    *
    *
    STEP 8:  trace back from the curretnt nodePtr to get all nodes along the path
    please write your code below
    *      
    */

    // terminatePtr 为 NULL 表示搜索失败（open set 耗尽仍未到达终点）。
    if (terminatePtr == NULL) {
        RCLCPP_WARN(logger(), "[A*]{failed} no path found to the goal");
        return path;   // 空路径
    }

    // 从终点沿 cameFrom 一路回溯到起点。
    GridNodePtr currentPtr = terminatePtr;
    while (currentPtr != NULL) {
        gridPath.push_back(currentPtr);
        currentPtr = currentPtr->cameFrom;
    }

    for (auto ptr: gridPath)
        path.push_back(ptr->coord);
        
    reverse(path.begin(),path.end());

    return path;
}
