#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>

#include <rclcpp/rclcpp.hpp>

#include <my_piper_gazebo/srv/attach.hpp>

using Attach = my_piper_gazebo::srv::Attach;

namespace my_piper_gazebo
{

class AttachDetachPlugin : public gazebo::WorldPlugin
{
public:
    AttachDetachPlugin() = default;
    ~AttachDetachPlugin() override
    {
        std::lock_guard<std::mutex> lock(mutex_);

        if(joint_){
            joint_ -> Detach();
            joint_ -> Fini();
            joint_.reset();
        }
    }

    void Load(gazebo::physics::WorldPtr world, sdf::ElementPtr sdf) override
    {
        world_ = world;

        ros_node_ = gazebo_ros::Node::Get(sdf, "attach_detach_plugin");

        attach_service_ = ros_node_ -> create_service<Attach>("attach",
        std::bind(&AttachDetachPlugin::AttachCallback, this, std::placeholders::_1, std::placeholders::_2));

        detach_service_ = ros_node_ -> create_service<Attach>("detach",
        std::bind(&AttachDetachPlugin::DetachCallback, this, std::placeholders::_1, std::placeholders::_2));

        RCLCPP_INFO(ros_node_ -> get_logger(), "Attach/Detach Plugin start succeed");
    }


private:


    void AttachCallback(const std::shared_ptr<Attach::Request> request,std::shared_ptr<Attach::Response> response){
        std::lock_guard<std::mutex> lock(mutex_);

        auto parent_model = world_ -> ModelByName(request -> parent_model);
        auto child_model = world_ -> ModelByName(request -> child_model);

        auto parent_link = parent_model -> GetLink(request -> parent_link);
        auto child_link = child_model -> GetLink(request -> child_link);

        joint_ = world_ -> Physics () -> CreateJoint("fixed", parent_model);
        joint_ -> SetName("fixed_joint");
        joint_ -> SetModel(parent_model);
        joint_ -> Attach(parent_link, child_link);
        joint_ -> Load(parent_link, child_link, ignition::math::Pose3d());
        joint_ -> Init();

        attached_parent_model_  = request -> parent_model;
        attached_parent_link_ = request -> parent_link;
        attached_child_model_ = request -> child_model;
        attached_child_link_ = request ->child_link;

        response -> success = true;
        response -> message = attached_parent_model_ + "::" + attached_parent_link_ + " to "
            + attached_child_model_ + "::" + attached_child_link_; 

    }

    void DetachCallback(
        const std::shared_ptr<Attach::Request> request, std::shared_ptr<Attach::Response> response){
            std::lock_guard<std::mutex> lock(mutex_);

            joint_ -> Detach();
            joint_ -> Fini();
            joint_.reset();

            response -> success  = true;
            response -> message = "Detached " + attached_parent_model_ + "::" + attached_parent_link_ + " to "
            + attached_child_model_ +"::"+ attached_child_link_;  

            attached_child_link_.clear();
            attached_child_model_.clear();
            attached_parent_link_.clear();
            attached_parent_model_.clear();
        }



    gazebo::physics::WorldPtr world_;
    gazebo::physics::JointPtr joint_;

    gazebo_ros::Node::SharedPtr ros_node_;

    rclcpp::Service<Attach>::SharedPtr attach_service_;
    rclcpp::Service<Attach>::SharedPtr detach_service_;

    std::mutex mutex_;

    std::string attached_parent_model_;
    std::string attached_parent_link_;
    std::string attached_child_model_;
    std::string attached_child_link_;


};
GZ_REGISTER_WORLD_PLUGIN(AttachDetachPlugin)
}
