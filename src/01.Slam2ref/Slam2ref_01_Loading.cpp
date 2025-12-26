//
// Created by Miguel A. Vega-Torres 2024 miguel.vegatorres@gmail.com
//
/*
 * PART 1. Load sessions and graph
 */
#include "01.Slam2ref/Slam2ref.h"

// 这个函数负责加载所有的会话(sessions)数据
void Slam2ref::loadAllSessions()
{
    // 从配置的sessions目录中加载查询会话和中心会话的位姿数据
    logInfo_cout("\033[1;32m Load sessions' pose data from: " , sessions_dir_ ,"\033[0m");
    for (auto &_session_entry : fs::directory_iterator(sessions_dir_))
    {
        std::string session_name = _session_entry.path().filename();
        // 检查会话名称是否为中心会话或查询会话,如果都不是则跳过
        // 目前系统设计为只处理两个会话(可扩展到N个会话的联合优化)
        if (!isTwoStringSame(session_name, central_sess_name_) & !isTwoStringSame(session_name, query_sess_name_))
        {
            continue;
        }

        // 根据会话类型分配会话索引
        int session_idx;
        if (isTwoStringSame(session_name, central_sess_name_))
            session_idx = central_sess_idx;  // central_sess_idx = 1
        else
            session_idx = query_sess_idx;    // query_sess_idx = 2

        std::string session_dir_path = _session_entry.path();

        // 为每个会话创建Session对象并加载其所有节点、边(来自TUM文件)和PCD文件
        sessions_.insert(std::make_pair(session_idx,
                                        Session(session_idx, session_name, session_dir_path,
                                                isTwoStringSame(session_name, central_sess_name_), load_only_scans_and_kitti_files)));
    }

    // 设置布尔值输出格式为true/false而不是1/0
    std::cout << std::boolalpha;
    logInfo_cout("\033[1;32m Total : ", sessions_.size() , " sessions are loaded.\033[0m");

    // 打印所有已加载会话的信息
    std::for_each(sessions_.begin(), sessions_.end(), [](auto &_sess_pair)
    { cout << " — " << _sess_pair.second.name_ << " (is central: " << _sess_pair.second.is_central_session_ << ")" << endl; });

} // loadSession


// 这个函数在加载完所有会话后立即执行,用于将会话添加到图优化结构中
void Slam2ref::addAllSessionsToGraph() 
{
    // 遍历所有已加载的会话
    for (auto &_sess_pair : sessions_)
    {
        auto &_sess = _sess_pair.second; // second存储实际的会话对象
        // first只是会话的索引值
        
        // 为每个会话初始化轨迹,通过添加锚点节点来固定轨迹
        initTrajectoryByAnchoring(_sess);
//        logInfo_cout("\033[1;35m Finished: initTrajectoryByAnchoring \033[0m");

        // 将会话的所有节点和边添加到中心图结构中
        addSessionToCentralGraph(_sess);
//        logInfo_cout("\033[1;35m Finished: addSessionToCentralGraph \033[0m");
    }
} // addAllSessionsToGraph


void Slam2ref::initTrajectoryByAnchoring(const Session &_sess) 
{
    // 这个函数用于为每个会话初始化轨迹,通过添加锚点节点来固定轨迹
    
    // 生成锚点节点的索引
    // 通过将会话索引(1或2)乘以最大节点数(100万)来生成唯一的锚点节点索引
    int this_session_anchor_node_idx = genAnchorNodeIdx(_sess.index_);

    // 根据会话类型添加先验因子:
    // - 对于中心会话:使用很小的噪声模型(priorNoise, 1e-102)来强制固定位姿
    // - 对于查询会话:使用较大的噪声模型(largeNoise)来允许更大的位姿调整
    // 两种情况下都使用原点(0,0,0)作为先验位姿
    if (_sess.is_central_session_)
    {
        gtSAMgraph.add(PriorFactor<gtsam::Pose3>(this_session_anchor_node_idx, poseOrigin, priorNoise)); // PriorNoiseValue = 1e-102; (最小噪声)
    }
    else
    {
        gtSAMgraph.add(PriorFactor<gtsam::Pose3>(this_session_anchor_node_idx, poseOrigin, largeNoise));
    }

    // 将锚点节点添加到初始估计中,位置设为原点
    initialEstimate.insert(this_session_anchor_node_idx, poseOrigin);
} // initTrajectoryByAnchoring



void Slam2ref::addSessionToCentralGraph(const Session &_sess)
{
    // 这个函数负责将一个会话的所有节点和边添加到中心图结构中
    
    // 首先添加节点,然后添加边
    // 1. 添加节点
    int counter = 0;
    for (auto &_node : _sess.nodes_)
    {
        int node_idx = _node.second.idx; // 节点索引在会话构造函数中已加载
        auto &curr_pose = _node.second.pose3;

        // 生成全局节点索引,将会话索引和节点索引组合
        int curr_node_global_idx = genGlobalNodeIdx(_sess.index_, node_idx);

        // 只有初始里程计节点(node_idx=0)会被添加到锚点节点之后
        if (node_idx == 0)
        {
            // 添加先验节点
            // 使用小噪声模型(priorNoise)将第一个位姿作为先验因子添加
            // 第一个节点通常在原点(0,0,0)
            gtSAMgraph.add(PriorFactor<gtsam::Pose3>(curr_node_global_idx, curr_pose, priorNoise));
            counter++;
        }
        else
        {
            // 这是与LT-SLAM的主要区别之一
            if(do_not_edit_central_session_)
            {
                // 如果是中心会话,为所有位姿添加约束,使其在优化过程中不被修改
                if (_sess.is_central_session_)
                {
                    gtSAMgraph.add(PriorFactor<gtsam::Pose3>(curr_node_global_idx, curr_pose, priorNoise));
                    counter++;
                }
            }
        }
        // 将里程计节点添加到初始估计中
        initialEstimate.insert(curr_node_global_idx, curr_pose);
    }

    // 打印调试信息
    if (is_display_debug_msgs_)
        cout << "\n\n...We added " << counter << " PriorFactors to the graph for the nodes in the session Nr." << _sess.index_ << " in addSessionToCentralGraph \n\n"
             << endl;

    // 2. 添加边
    for (auto &_edge : _sess.edges_)
    {
        // 获取边的起始和结束节点索引
        int from_node_idx = _edge.second.from_idx;
        int to_node_idx = _edge.second.to_idx;

        // 转换为全局节点索引
        int from_node_global_idx = genGlobalNodeIdx(_sess.index_, from_node_idx);
        int to_node_global_idx = genGlobalNodeIdx(_sess.index_, to_node_idx);

        gtsam::Pose3 relative_pose = _edge.second.relative;
        
        // 如果是相邻节点之间的边,使用里程计噪声模型
        if (std::abs(to_node_idx - from_node_idx) == 1)
        {
            // 添加里程计边(时序连续)
            gtSAMgraph.add(BetweenFactor<gtsam::Pose3>(from_node_global_idx, to_node_global_idx, relative_pose, odomNoise));
            if (is_display_debug_msgs_)
                cout << "add an odom edge between " << from_node_global_idx << " and " << to_node_global_idx << endl;
        }
        else // 如果不是相邻节点,说明是回环边,使用鲁棒噪声模型
        {
            // 添加回环边
            gtSAMgraph.add(BetweenFactor<gtsam::Pose3>(from_node_global_idx, to_node_global_idx, relative_pose, robustNoise));
            if (is_display_debug_msgs_)
                cout << "add a loop edge between " << from_node_global_idx << " and " << to_node_global_idx << endl;
        }
    }
}

gtsam::Pose3 Slam2ref::getPoseOfIsamUsingKey(const Key _key)
{
    const Value &pose_value = isam->calculateEstimate(_key);
    auto p_pose_value = dynamic_cast<const gtsam::GenericValue<gtsam::Pose3> *>(&pose_value);
    gtsam::Pose3 pose = gtsam::Pose3{p_pose_value->value()};
    return pose;
}
