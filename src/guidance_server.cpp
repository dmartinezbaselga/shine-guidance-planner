#include "guidance_planner/global_guidance.h"
#include "guidance_planner/types.h"
#include <guidance_planner/paths.h>

#include <dynamic_reconfigure/server.h>
#include <guidance_planner/GuidancePlannerConfig.h>
#include <guidance_planner/ObstacleMSG.h>
#include <guidance_planner/TrajectoryMSG.h>
#include <guidance_planner/guidances_Hcost.h>
#include <guidance_planner/guidances.h>
#include <rviz_visual_tools/rviz_visual_tools.h>

#include <ros/ros.h>

using namespace GuidancePlanner;

void IntegrationExceptionHandler (const char *reason, const char *file, int line, int err){
    gsl_stream_printf ("ERROR", file, line, reason);
    fflush (stdout);
    fprintf (stderr, "Customized GSL error handler invoked.\n");
    fflush (stderr);

    // abort ();
    throw IntegrationException();
}

class GuidanceServer
{
private:
    ros::NodeHandle nh;
    ros::ServiceServer guidance_srv, guidance_truth_srv, guidance_cost_srv, guidance_Hcost_srv;
    GlobalGuidance guidance;
    GuidancePlanner::Config *config;
    std::unique_ptr<RosTools::ROSMarkerPublisher> robot_visual_, traj_visual_, h_ref_visual_;
    ros::Publisher ped_model_visuals_;
    std::vector<float> colors_ = {217, 83, 25, 0, 114, 189, 119, 172, 48, 126, 47, 142, 237, 177, 32, 77, 190, 238, 162, 19, 47, 256, 153, 256, 0, 103, 256};


public:
    GuidanceServer()
    {
        this->nh = ros::NodeHandle("guidance_server");
        this->guidance_Hcost_srv = this->nh.advertiseService("/get_guidances_Hcost", &GuidanceServer::guidances_Hcost_callback, this);
        this->config = guidance.GetConfig(); // Retrieves the configuration file, if you need it
        gsl_set_error_handler(&IntegrationExceptionHandler);
        robot_visual_.reset(new RosTools::ROSMarkerPublisher(nh, "pedestrian_simulator/robot", "map", 5));
        traj_visual_.reset(new RosTools::ROSMarkerPublisher(nh, "pedestrian_simulator/blue_traj", "map", 5));
        h_ref_visual_.reset(new RosTools::ROSMarkerPublisher(nh, "pedestrian_simulator/left_traj", "map", 5));
        ped_model_visuals_ = nh.advertise<visualization_msgs::MarkerArray>("/pedestrian_simulator/visualization", 5);
    }
    
    bool guidances_Hcost_callback(guidance_planner::guidances_Hcost::Request &req, guidance_planner::guidances_Hcost::Response &res)
    {
        try{
            guidance.Reset();
            guidance.SetStart(Eigen::Vector2d(req.x, req.y), req.oriantation, req.v); // Position, yaw angle, velocity magnitude
            std::vector<Goal> goals;
            for (size_t i = 0; i < req.goals_x.size(); i++)
            {
                goals.emplace_back(Eigen::Vector2d(req.goals_x[i], req.goals_y[i]), 1.);
            }
            guidance.SetGoals(goals);
            std::vector<GuidancePlanner::Obstacle> obstacles_vec;
            for (size_t i = 0; i < req.obstacles.size(); i++)
            {
                std::vector<Eigen::Vector2d> obs_pos;
                PRM_LOG("Request obstacle len: " << req.obstacles[i].pos_x.size());
                int last_no_nan = -1;
                for (size_t j = 0; j < req.obstacles[i].pos_x.size(); j++)
                {
                    if (!isnan(req.obstacles[i].pos_x[j]) && !isnan(req.obstacles[i].pos_y[j])){
                        obs_pos.emplace_back(req.obstacles[i].pos_x[j], req.obstacles[i].pos_y[j]);
                        last_no_nan = j;
                    }
                    else{
                        if (last_no_nan == -1){
                            j++;
                            while (isnan(req.obstacles[i].pos_x[j]) || isnan(req.obstacles[i].pos_y[j])){
                                j++;
                            }
                            last_no_nan = j;
                            for (size_t aux_j = 0; aux_j < j; aux_j++){
                                obs_pos.emplace_back(req.obstacles[i].pos_x[last_no_nan], req.obstacles[i].pos_y[last_no_nan]);
                            }
                        }
                        obs_pos.emplace_back(req.obstacles[i].pos_x[last_no_nan], req.obstacles[i].pos_y[last_no_nan]);
                    }
                }
                obstacles_vec.push_back(GuidancePlanner::Obstacle(req.obstacles[i].id, obs_pos, req.obstacles[i].radius));
            }
            std::vector<RosTools::Halfspace> static_obstacles;
            for (size_t i = 0; i < req.static_x.size(); i++)
            {
                static_obstacles.emplace_back(Eigen::Vector2d(req.static_x[i], req.static_y[i]), req.static_n[i]);
            }
            guidance.LoadObstacles(obstacles_vec, static_obstacles);
            // Update (i.e., compute) the guidance trajectories
            guidance.Update();
            // Show some results:
            bool success = guidance.Succeeded();
            res.success = success;
            if (success)
            {
                std::vector<GuidancePlanner::Node *> truth_vec_node;
                for (size_t i_node = 0; i_node < req.truth.x.size(); i_node++)
                {
                    SpaceTimePoint point(req.truth.x[i_node], req.truth.y[i_node], i_node);
                    truth_vec_node.emplace_back(new Node(i_node, point, NodeType::NONE));
                }
                GeometricPath truth_path(truth_vec_node);
                // ROS_INFO_STREAM("Guidance planner found: " << guidance.NumberOfGuidanceTrajectories() << " trajectories");
                for (int i = 0; i < guidance.NumberOfGuidanceTrajectories(); i++)
                {
                    CubicSpline3D &guidance_spline = guidance.GetGuidanceTrajectory(i).spline;
                    RosTools::CubicSpline2D<tk::spline> guidance_trajectory = guidance_spline.GetTrajectory(); // Retrieves the trajectory: t -> (x, y))
                    std::vector<double> x_traj, y_traj;
                    for (double t = 0; t <= (double)truth_vec_node.size() * Config::DT; t += Config::DT)
                    {
                        Eigen::Vector2d pos = guidance_trajectory.GetPoint(t);
                        x_traj.emplace_back(pos.x());
                        y_traj.emplace_back(pos.y());
                    }
                    guidance_planner::TrajectoryMSG traj;
                    traj.x = x_traj;
                    traj.y = y_traj;
                    res.trajectories.emplace_back(traj);
                    res.costs.emplace_back(guidance.GetHomotopicCost(i, truth_path));
                    guidance_planner::RefAvoidanceMSG h_signature_msg;
                    std::vector<bool> right = guidance.DifferentHomoRef(i, Eigen::Vector2d(req.goals_x[0], req.goals_y[0]));
                    for(int i_obs = 0; i_obs < (int)right.size(); i_obs++){
                        h_signature_msg.ref_avoidance.push_back((double)right[i_obs]);
                    }
                    res.h_signature.emplace_back(h_signature_msg);
                }
                // guidance.Visualize();
                // VisualizeRobot(req.x, req.y, 0.3);
                // VisualizePedestrians(obstacles_vec);
                // VisualizeLeft(guidance.GetGuidanceTrajectory(0).path.path.nodes_.front(), guidance.GetGuidanceTrajectory(0).path.path.nodes_.back());
                // VisualizeBlue(1);
                // guidance.VisualizePath(truth_path);
                ros::spinOnce();
                // CubicSpline3D& guidance_spline = guidance.GetGuidanceTrajectory(0);

                /** @note If you decide on a used path, you can provide this feedback to the guidance planner and it will remember which path is best */
                // int used_trajectory_id = guidance.GetUsedTrajectory()
                // guidance.SetUsedTrajectory(int spline_id);
            }
            else
            {
                ROS_WARN("\tGuidance planner found no trajectories that reach any of the goals!");
            }
            return true;
        }
        catch (IntegrationException& ie){
            res.success = false;
            ROS_WARN("\tGuidance planner found no trajectories that reach any of the goals!");
            return true;
        }
    }
    void VisualizeRobot(double x, double y, double radius)
    {


        RosTools::ROSPointMarker &obstacle_marker = robot_visual_->getNewPointMarker("CYLINDER");
        obstacle_marker.setColorInt(0, 1.);
        obstacle_marker.setScale(radius * 2,
                                radius * 2,
                                0.1);

        obstacle_marker.addPointMarker(Eigen::Vector3d(x, y, 0.05));

        robot_visual_->publish();
    }

    void VisualizePedestrians(std::vector<GuidancePlanner::Obstacle>& pedestrians)
    {

        visualization_msgs::MarkerArray markers;
        visualization_msgs::Marker marker;
        marker.header.frame_id = "map";
        marker.header.stamp = ros::Time::now();

        int cur_id = 0;
        for (auto &ped : pedestrians) // Publish a pedestrian model
        {
            if (ped.positions_.size() > 1){
                marker.id = ped.id_;

                marker.type = visualization_msgs::Marker::MESH_RESOURCE;
                marker.mesh_resource = "package://pedestrian_simulator/models/walking.dae";
                marker.pose.position.x = ped.positions_[0].x();
                marker.pose.position.y = ped.positions_[0].y();
                marker.pose.position.z = 0;

                // Account for the origin rotation in the velocity
                double angle = std::atan2(ped.positions_[1].y() - ped.positions_[0].y(), ped.positions_[1].x() - ped.positions_[0].x());
                tf::Quaternion q = tf::createQuaternionFromRPY(0., 0., angle + M_PI / 2.);
                geometry_msgs::Quaternion result;
                marker.pose.orientation.x = q.getX();
                marker.pose.orientation.y = q.getY();
                marker.pose.orientation.z = q.getZ();
                marker.pose.orientation.w = q.getW();

                marker.scale.x = 1.0;
                marker.scale.y = 1.0;
                marker.scale.z = 1.0;

                // Consistent with LMPCC

                int select = ped.id_;
                
                select %= (int)(colors_.size() / 3); // We only have 20 values
                select = (int)(colors_.size() / 3) - 1 - select;

                marker.color.r = colors_[3 * select + 0]/255.;
                marker.color.g = colors_[3 * select + 1]/255.;
                marker.color.b = colors_[3 * select + 2]/255.;

                marker.color.a = 1.0;
                markers.markers.push_back(marker);
                cur_id++;
            }
        }
        while (markers.markers.size()<=10){
            visualization_msgs::Marker marker;
            marker.id = markers.markers.size();
            marker.action = visualization_msgs::Marker::DELETE;
            markers.markers.push_back(marker);
        }
        ped_model_visuals_.publish(markers);
    }
    void VisualizeBlue(int spline_id){
        auto spline = guidance.GetGuidanceTrajectory(spline_id).spline;
        RosTools::ROSLine &line = traj_visual_->getNewLine();
        line.setScale(0.3, 0.3);

        RosTools::ROSTextMarker text_marker = traj_visual_->getNewTextMarker();
        text_marker.setScale(1.0);
        text_marker.setColorInt(3.0, 1.0, RosTools::Colormap::BRUNO);
        line.setColorInt(3.0, 1.0, RosTools::Colormap::BRUNO);
        std::vector<Eigen::Vector3d> &points = spline.GetSamples(); // Get samples on the current spline
        for (size_t j = 0; j < points.size(); j++)
        {
            Eigen::Vector3d &cur_vec = points[j];

            if (j > 0)
            {
            Eigen::Vector3d &prev_vec = points[j - 1];
            line.addLine(prev_vec, cur_vec);
            }
        }
        traj_visual_->publish();
    }

    void VisualizeLeft(const Node* start, const Node* goal){
        std::vector<Eigen::Vector3d> points;
        RosTools::ROSLine &line = h_ref_visual_->getNewLine();
        line.setColorInt(4.0, 1.0, RosTools::Colormap::BRUNO);

        line.setScale(0.3, 0.3);

        double max_time = goal->point_.Time()*0.4;
        points.push_back(start->point_.vec);
        points.push_back(Eigen::Vector3d(start->point_.Pos()(0), start->point_.Pos()(1), -0.1));
        points.push_back(Eigen::Vector3d(start->point_.Pos()(0), start->point_.Pos()(1)-100, -0.1));
        points.push_back(Eigen::Vector3d(start->point_.Pos()(0), start->point_.Pos()(1)-100, max_time + 0.1));
        points.push_back(Eigen::Vector3d(goal->point_.Pos()(0), start->point_.Pos()(1)-100, max_time + 0.1));
        points.push_back(Eigen::Vector3d(goal->point_.Pos()(0), goal->point_.Pos()(1), max_time + 0.1));
        points.push_back(Eigen::Vector3d(goal->point_.Pos()(0), goal->point_.Pos()(1), max_time));
 
        for (size_t j = 0; j < points.size(); j++)
        {
            Eigen::Vector3d &cur_vec = points[j];

            if (j > 0)
            {
            Eigen::Vector3d &prev_vec = points[j - 1];
            line.addLine(prev_vec, cur_vec);
            }
        }
        h_ref_visual_->publish();
    }
};

int main(int argc, char **argv)
{
    try
    {
        ROS_INFO("Starting Guidance Server");
        ros::init(argc, argv, ros::this_node::getName());
        GuidanceServer srv;
        ros::spin();
    }
    catch (ros::Exception &e)
    {
        ROS_ERROR("Guidance server: Error occured: %s ", e.what());
        exit(1);
    }

    return 0;
}
