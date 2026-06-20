#ifndef LASERSCAN_HPP
#define LASERSCAN_HPP

#include "sensor_msgs/msg/laser_scan.hpp"
class LaserScanData 
{
    private:
        // Minimum detected distance in front of the robot
        double min_distance_front;

        // Minimum detected distance on the right side of the robot
        double min_distance_right;

        // Number of laser scan indices used for obstacle detection
        int laser_range_index;
    
    public:
        LaserScanData();

        // Callback function for processing laser scan data
        void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scanMessage);
        
        // Check whether an obstacle exists in front of the robot
        bool obstacle_front(double obs_dis);
        
        // Check whether an obstacle exists on the right side of the robot
        bool obstacle_right(double obs_dis);
        
        // Set laser scan angle/index range used for obstacle detection
        void setLaserRange(int laser_range);
};

#endif