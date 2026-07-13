#include "control.h"
#include "debug.h"
#include "recognize.h"
#include "logger.h"
#include <thread>

const string rgb_topic = "/camera/rgb/image_raw";
const string depth_topic = "/camera/depth/image_raw";

string RGBmask_dir = "./src/robot_sim/experiment/grasp/img/RGB_mask.png";

bool display_running = true;
bool recognize_running = true;
bool control_running = true;
cv::Mat RGB_mask_global;

void recognizeThread()
{
    LOGI("Recognize", "recognizeThread started!");
    int count = 0;
    while (recognize_running)
    {
        count++;
        if (count % 100 == 0)
        {
            LOGI("Recognize", "RGB.empty=" + std::to_string(RGB_img.empty()) + 
                 ", Depth.empty=" + std::to_string(Depth_img.empty()) + 
                 ", count=" + std::to_string(count));
        }
        
        if (!RGB_img.empty() && !Depth_img.empty())
        {
            recognize(RGB_mask_global);
        }
        usleep(30000);
    }
    LOGI("Recognize", "recognizeThread exiting!");
}

void controlThread()
{
    LOGI("Control", "controlThread started!");
    int count = 0;
    while (control_running)
    {
        count++;
        if (count % 10 == 0)
        {
            LOGI("Control", "enable_move_and_grasp=" + std::to_string(enable_move_and_grasp_flag) + 
                 ", enable_move_obj=" + std::to_string(enable_move_obj_flag) + 
                 ", count=" + std::to_string(count));
        }
        
        if (enable_move_and_grasp_flag)
        {
            enable_move_and_grasp_flag = false;
            
            if (cancel_grasp_flag)
            {
                cancel_grasp_flag = false;
                LOGI("Control", "Grasp cancelled, resetting...");
                grasp(0.8);
                go_home();
                continue;
            }
            
            double z = target_pos_3d.z;
            if (z < -0.19) z = -0.19;
            z = z + 1.2;
            double gripper_angle = 0.0033113173071797 * grasp_distance + 0.127363015998244;
            LOGI("Control", "Moving to: x=" + std::to_string(target_pos_3d.x) + 
                 ", y=" + std::to_string(target_pos_3d.y) + 
                 ", z=" + std::to_string(z) + 
                 ", dir=" + std::to_string(main_direction));
            
            move(target_pos_3d.x, target_pos_3d.y, z + 0.1, eelink_roll, eelink_pitch, main_direction);
            
            if (cancel_grasp_flag)
            {
                cancel_grasp_flag = false;
                LOGI("Control", "Grasp cancelled after first move, resetting...");
                grasp(0.8);
                go_home();
                continue;
            }
            
            move(target_pos_3d.x, target_pos_3d.y, z, eelink_roll, eelink_pitch, main_direction);
            
            if (cancel_grasp_flag)
            {
                cancel_grasp_flag = false;
                LOGI("Control", "Grasp cancelled after second move, resetting...");
                grasp(0.8);
                go_home();
                continue;
            }
            
            grasp(0.33);
            go_home();
            
            if (cancel_grasp_flag)
            {
                cancel_grasp_flag = false;
                LOGI("Control", "Grasp cancelled after go_home, resetting...");
                grasp(0.8);
                continue;
            }
            
            move(-0.465, 0.24, 1.4, 0.0, 0.0, 0.0);
            
            if (cancel_grasp_flag)
            {
                cancel_grasp_flag = false;
                LOGI("Control", "Grasp cancelled after place, resetting...");
                grasp(0.8);
                go_home();
                continue;
            }
            
            grasp(0.8);
            go_home();
            LOGI("Control", "Auto grasp completed!");
        }
        
        if (enable_move_obj_flag)
        {
            enable_move_obj_flag = false;
            move_obj(obj_name, obj_x, obj_y, obj_z, obj_roll, obj_pitch, obj_yaw);
            LOGI("Control", "move obj done!");
        }
        
        if (reset_obj_pos_flag)
        {
            reset_obj_pos_flag = false;
            reset_obj_pos();
            LOGI("Control", "reset obj pos done!");
        }
        
        if (enable_moveit_flag)
        {
            enable_moveit_flag = false;
            move(eelink_x, eelink_y, eelink_z, eelink_roll, eelink_pitch, eelink_yaw);
            LOGI("Control", "moveit done!");
        }
        
        if (enable_grasp_flag)
        {
            enable_grasp_flag = false;
            grasp(grasp_angle);
            LOGI("Control", "grasp done!");
        }
        
        usleep(100000);
    }
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "robot_sim");
    
    Logger::instance().init("./logs", "robot_sim");
    LOGI("Main", "use geometric method to grasp!");
    
    ros::NodeHandle nh;
    cv::startWindowThread();
    image_transport::ImageTransport it(nh);
    image_transport::Subscriber rgb_sub = it.subscribe(rgb_topic, 1, rgb_Callback);
    image_transport::Subscriber depth_sub = it.subscribe(depth_topic, 1, depth_Callback);

    dynamic_reconfigure::Server<robot_sim::graspConfig> server;
    dynamic_reconfigure::Server<robot_sim::graspConfig>::CallbackType callback;

    callback = boost::bind(&grasp_dynamic_callback, _1);
    server.setCallback(callback);

    ros::AsyncSpinner spinner(4);
    spinner.start();

    std::thread recognize_thread(recognizeThread);
    std::thread control_thread(controlThread);

    ros::Rate loop_rate(30);

    go_home();
    grasp(0.6);
    grasp(0.8);
    reset_obj_pos();

    RGB_mask_global = imread(RGBmask_dir, cv::IMREAD_UNCHANGED);

    recognize_init();

    LOGI("Main", "All initialized, entering main loop. Log dir: " + Logger::instance().getLogDir());

    while (ros::ok())
    {
        static int loop_count = 0;
        loop_count++;
        if (loop_count % 100 == 0)
        {
            LOGI("Main", "RGB.empty=" + std::to_string(RGB_img.empty()) + 
                 ", Depth.empty=" + std::to_string(Depth_img.empty()) + 
                 ", loop_count=" + std::to_string(loop_count));
        }
        
        if (!RGB_img.empty())
        {
            cv::imshow("1 rgb_img", RGB_img);
        }
        if (!Depth_img.empty())
        {
            cv::imshow("2 depth_img", Depth_img);
        }
        cv::waitKey(1);
        
        if (save_image_flag)
        {
            save_image_flag = false;
            static int image_index = 1;
            char text[20];
            sprintf(text, "./src/robot_sim/experiment/grasp/img/RGB_%d.png", image_index);
            imwrite(text, RGB_img);
            sprintf(text, "./src/robot_sim/experiment/grasp/img/Depth_%d.png", image_index);
            imwrite(text, Depth_img);
            LOGI("Main", "save image " + std::to_string(image_index) + " done");
            image_index++;
        }
        
        ros::spinOnce();
        loop_rate.sleep();
    }
    LOGI("Main", "Shutting down...");
    recognize_running = false;
    control_running = false;
    recognize_thread.join();
    control_thread.join();
    LOGI("Main", "All threads stopped, exiting");
    return 0;
}
