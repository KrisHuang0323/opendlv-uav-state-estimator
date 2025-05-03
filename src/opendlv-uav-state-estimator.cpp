/*
 * Copyright (C) 2018  Christian Berger
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

 #include "cluon-complete.hpp"
 #include "opendlv-standard-message-set.hpp"
 
 #include <opencv2/highgui/highgui.hpp>
 #include <opencv2/imgproc/imgproc.hpp>
 
 #include <cstdint>
 #include <iostream>
 #include <memory>
 #include <mutex>
 
 int32_t main(int32_t argc, char **argv) {
     int32_t retCode{1};
     auto cmd = cluon::getCommandlineArguments(argc, argv);
     if ( (0 == cmd.count("cid")) ) {
         std::cerr << "You should include the cid to start communicate in OD4Session" << std::endl;
         return retCode;
     }

     int16_t maptype{0};
     if ( (0 == cmd.count("maptype")) ) {
         std::cerr << "You should include the maptype to start..." << std::endl;
         return retCode;
     }
     else{
         maptype = static_cast<int16_t>(std::stoi(cmd["maptype"]));
     }

     float chpadx{0.0f};
     if ( (0 == cmd.count("chpadx")) ) {
         std::cerr << "You should include the chpadx to start..." << std::endl;
         return retCode;
     }
     else{
         chpadx = static_cast<float>(std::stof(cmd["chpadx"]));
     }

     float chpady{0.0f};
     if ( (0 == cmd.count("chpady")) ) {
         std::cerr << "You should include the chpady to start..." << std::endl;
         return retCode;
     }
     else{
         chpady = static_cast<float>(std::stof(cmd["chpady"]));
     }
     
    std::string const name = (cmd.count("name") != 0) ? cmd["name"] : "video0.i420"; // Or video0.argb
    uint32_t const width = (cmd.count("width") != 0) ? static_cast<uint32_t>(std::stoi(cmd["width"])) : 640;
    uint32_t const height = (cmd.count("height") != 0) ? static_cast<uint32_t>(std::stoi(cmd["height"])) : 480;
    bool const verbose{cmd.count("verbose") != 0};

    // Attach to the shared memory.
    std::unique_ptr<cluon::SharedMemory> sharedMemory{new cluon::SharedMemory{name}};
    if (sharedMemory && sharedMemory->valid()) {
        std::clog << argv[0] << ": Attached to shared memory '" << sharedMemory->name() << " (" << sharedMemory->size() << " bytes)." << std::endl;
    }
    else{
        std::cerr << "Failed to attach to shared memory" << std::endl;
    }

    // Interface to a running OpenDaVINCI session; here, you can send and receive messages.
    cluon::OD4Session od4{static_cast<uint16_t>(std::stoi(cmd["cid"]))};

    struct cfPos {
        float x;
        float y;
    };
    std::mutex stateMutex;
    cfPos cur_pos{-4.0f, -4.0f};
    cfPos target_pos{-4.0f, -4.0f};
    cfPos target1_pos{-4.0f, -4.0f};
    cfPos ball_pos{-4.0f, -4.0f};
    int FRAME_ID = 0;
    auto onFrame{[&cur_pos, &target_pos, &target1_pos, &ball_pos, &stateMutex, &maptype](cluon::data::Envelope &&envelope)
    {
        uint32_t const senderStamp = envelope.senderStamp();
        auto frame = cluon::extractMessage<opendlv::sim::Frame>(std::move(envelope));
        std::lock_guard<std::mutex> lck(stateMutex);
        switch (senderStamp) {
            case 0: 
                cur_pos.x = frame.x();
                cur_pos.y = frame.y();
                break;
            case 1: 
                target_pos.x = frame.x();
                target_pos.y = frame.y();
                break;
            case 2: 
                ball_pos.x = frame.x();
                ball_pos.y = frame.y();
                break;
            case 3:
                if ( maptype == 1 ){
                    target1_pos.x = frame.x();
                    target1_pos.y = frame.y();
                }
                break;
        }
    }};
    od4.dataTrigger(opendlv::sim::Frame::ID(), onFrame);

    std::atomic<float> front{0};
    std::atomic<float> rear{0};
    std::atomic<float> left{0};
    std::atomic<float> right{0};
    auto onDistance = [&front, &rear, &left, &right](cluon::data::Envelope &&env){
        auto senderStamp = env.senderStamp();
        // Now, we unpack the cluon::data::Envelope to get the desired DistanceReading.
        opendlv::proxy::DistanceReading dr = cluon::extractMessage<opendlv::proxy::DistanceReading>(std::move(env));
        // Store distance readings.
       //  std::lock_guard<std::mutex> lck(distancesMutex);
        switch (senderStamp) {
            case 0: front = dr.distance(); break;
            case 1: rear = dr.distance(); break;
            case 2: left = dr.distance(); break;
            case 3: right = dr.distance(); break;
        }
    };
    // Finally, we register our lambda for the message identifier for opendlv::proxy::DistanceReading.
    od4.dataTrigger(opendlv::proxy::DistanceReading::ID(), onDistance);

    std::atomic<int16_t> nTargetFoundTimer{0};
    auto onTargetStateRead = [&nTargetFoundTimer](cluon::data::Envelope &&env){
        auto senderStamp = env.senderStamp();
        // Now, we unpack the cluon::data::Envelope to get the desired DistanceReading.
        opendlv::logic::sensation::TargetFoundState tState = cluon::extractMessage<opendlv::logic::sensation::TargetFoundState>(std::move(env));
        // Store distance readings.
       //  std::lock_guard<std::mutex> lck(distancesMutex);
       if ( senderStamp == 0 ){
            nTargetFoundTimer = tState.target_found_count();
       }
    };
    // Finally, we register our lambda for the message identifier for opendlv::proxy::DistanceReading.
    od4.dataTrigger(opendlv::logic::sensation::TargetFoundState::ID(), onTargetStateRead);

    bool taskCompleted = false;
    auto onCFlagRead = [&taskCompleted](cluon::data::Envelope &&env){
        auto senderStamp = env.senderStamp();
        // Now, we unpack the cluon::data::Envelope to get the desired DistanceReading.
        opendlv::logic::sensation::CompleteFlag cFlagessage = cluon::extractMessage<opendlv::logic::sensation::CompleteFlag>(std::move(env));
        
        // Store aim direction readings.
        //  std::lock_guard<std::mutex> lck(aimDirectionMutex);
        if ( senderStamp == 0 ){
            if ( cFlagessage.task_completed() == 1 )
                taskCompleted = true;
            else
                taskCompleted = false;
        }
    };
    // Finally, we register our lambda for the message identifier for opendlv::proxy::DistanceReading.
    od4.dataTrigger(opendlv::logic::sensation::CompleteFlag::ID(), onCFlagRead);

    // Endless loop; end the program by pressing Ctrl-C.    
    bool isCloseToBall = false;
    int nTooCloseToBallCount = 0;
    double ball_Count = 0.0f;
    auto closeBallStartTime = std::chrono::high_resolution_clock::now();
    auto closeBallEndTime = std::chrono::high_resolution_clock::now();

    bool isCloseToStaticObs = false;
    int nTooCloseToStaticObsCount = 0;
    double staticObs_Count = 0.0f;
    auto closeStaticObsStartTime = std::chrono::high_resolution_clock::now();
    auto closeStaticObsEndTime = std::chrono::high_resolution_clock::now();  
    
    int16_t isChpadFound{0};
    while (od4.isRunning()) {
        cv::Mat img;

        // Wait for a notification of a new frame.
        sharedMemory->wait();

        // Lock the shared memory.
        sharedMemory->lock();
        {
            // Copy image into cvMat structure.
            // Be aware of that any code between lock/unlock is blocking
            // the camera to provide the next frame. Thus, any
            // computationally heavy algorithms should be placed outside
            // lock/unlock
            cv::Mat wrapped(height, width, CV_8UC4, sharedMemory->data());
            img = wrapped.clone();
        }
        sharedMemory->unlock();

        // TODO: Do something with the frame.
        cv::Mat hsv;
        cv::cvtColor(img, hsv, cv::COLOR_BGR2HSV);
        
        cv::Mat target_object;
        cv::Mat obstacle_object;
        cv::Mat chpad_object;
        cv::inRange(hsv, cv::Scalar(55,245,245), cv::Scalar(65,255,255), target_object);
        cv::inRange(hsv, cv::Scalar(125,245,245), cv::Scalar(155,255,255), obstacle_object);
        cv::inRange(hsv, cv::Scalar(100, 245,245), cv::Scalar(140, 255, 255), chpad_object);

        std::vector<std::vector<cv::Point>> contours_target;
        cv::findContours(target_object, contours_target, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        std::vector<cv::Point> Poly;
        std::vector<cv::Point> Hull;
        float center_x_target{img.cols / 2};
        float center_y_target{img.rows};
        float dist_target{-1.0f};
        float aimDirection_target{-4.0f};
        if ( contours_target.size() > 0 ){
            cv::approxPolyDP(contours_target[0],Poly,cv::arcLength(contours_target[0],true)*0.04,true);
            cv::convexHull(Poly,Hull);
            cv::Moments M = cv::moments(Hull);
            if ( Hull.size() < 3 ){
                center_x_target = Hull[0].x;
                center_y_target = Hull[0].y;
            }
            else{
                center_x_target = static_cast<float>(M.m10 / (M.m00 + 1e-5));
                center_y_target = static_cast<float>(M.m01 / (M.m00 + 1e-5));
            }
            cv::Rect IndicateRect = cv::boundingRect(Hull);
            cv::rectangle(img, cv::Point(IndicateRect.x,IndicateRect.y), cv::Point(IndicateRect.x + IndicateRect.width,IndicateRect.y + IndicateRect.height), cv::Scalar(255,0,0), 5);
            
            // Calculate distance
            dist_target = std::sqrt(std::pow(img.cols / 2 - center_x_target,2) + std::pow(img.rows - center_y_target,2));

            // Calculate aim direction
            aimDirection_target = std::atan2(img.cols / 2 - center_x_target,img.rows - center_y_target);
        }

        std::vector<std::vector<cv::Point>> contours_obstacle;
        cv::findContours(obstacle_object, contours_obstacle, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        float center_x_obs{img.cols / 2};
        float center_y_obs{img.rows};
        float dist_obs{-1.0f};
        float aimDirection_obs{-4.0f};
        if ( contours_obstacle.size() > 0 ){
            cv::approxPolyDP(contours_obstacle[0],Poly,cv::arcLength(contours_obstacle[0],true)*0.04,true);
            cv::convexHull(Poly,Hull);
            cv::Moments M = cv::moments(Hull);
            if ( Hull.size() < 3 ){
                center_x_obs = Hull[0].x;
                center_y_obs = Hull[0].y;
            }
            else{
                center_x_obs = static_cast<float>(M.m10 / (M.m00 + 1e-5));
                center_y_obs = static_cast<float>(M.m01 / (M.m00 + 1e-5));
            }
            cv::Rect IndicateRect = cv::boundingRect(Hull);
            cv::rectangle(img, cv::Point(IndicateRect.x,IndicateRect.y), cv::Point(IndicateRect.x + IndicateRect.width,IndicateRect.y + IndicateRect.height), cv::Scalar(0,0,255), 5);
        
            // Calculate distance
            dist_obs = std::sqrt(std::pow(img.cols / 2 - center_x_obs,2) + std::pow(img.rows - center_y_obs,2));

            // Calculate aim direction
            aimDirection_obs = std::atan2(img.cols / 2 - center_x_obs,img.rows - center_y_obs);
        }

        std::vector<std::vector<cv::Point>> contours_chpad;
        cv::findContours(chpad_object, contours_chpad, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        float center_x_chpad{img.cols / 2};
        float center_y_chpad{img.rows};
        float dist_chpad{-1.0f};
        float aimDirection_chpad{-4.0f};
        if ( contours_chpad.size() > 0 ){
            cv::approxPolyDP(contours_chpad[0],Poly,cv::arcLength(contours_chpad[0],true)*0.04,true);
            cv::convexHull(Poly,Hull);
            cv::Moments M = cv::moments(Hull);
            // float area = cv::contourArea(Hull);
            // if ( area > 100.0f ){
            {
                if ( Hull.size() < 3 ){
                    center_x_chpad = Hull[0].x;
                    center_y_chpad = Hull[0].y;
                }
                else{
                    center_x_chpad = static_cast<float>(M.m10 / (M.m00 + 1e-5));
                    center_y_chpad = static_cast<float>(M.m01 / (M.m00 + 1e-5));
                }
                cv::Rect IndicateRect = cv::boundingRect(Hull);
                cv::rectangle(img, cv::Point(IndicateRect.x,IndicateRect.y), cv::Point(IndicateRect.x + IndicateRect.width,IndicateRect.y + IndicateRect.height), cv::Scalar(0,255,0), 5);
                
                // Calculate distance
                dist_chpad = std::sqrt(std::pow(img.cols / 2 - center_x_chpad,2) + std::pow(img.rows - center_y_chpad,2));
    
                // Calculate aim direction
                aimDirection_chpad = std::atan2(img.cols / 2 - center_x_chpad,img.rows - center_y_chpad);
            }
        }

        if (verbose){
            if ( contours_target.size() > 0 ){
                cv::line(img,cv::Point2f(img.cols / 2,img.rows),cv::Point2f(center_x_target,center_y_target),cv::Scalar(0,255,0));
                cv::putText(img, "Dist target: " + std::to_string(dist_target)
                , cv::Point(img.cols / 2,img.rows - 40), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0,255,0));
                cv::putText(img, "Aim direction target: " + std::to_string(aimDirection_target)
                , cv::Point(img.cols / 2,img.rows - 20), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0,255,0)); 
            }

            if ( contours_obstacle.size() > 0 ){
                cv::line(img,cv::Point2f(img.cols / 2,img.rows),cv::Point2f(center_x_obs,center_y_obs),cv::Scalar(0,0,255));      
                cv::putText(img, "Dist obs: " + std::to_string(dist_obs)
                , cv::Point(img.cols / 2,img.rows - 80), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0,0,255));
                cv::putText(img, "Aim direction obs: " + std::to_string(aimDirection_obs)
                , cv::Point(img.cols / 2,img.rows - 60), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0,0,255));  
            }

            if ( contours_chpad.size() > 0 ){
                cv::line(img,cv::Point2f(img.cols / 2,img.rows),cv::Point2f(center_x_chpad,center_y_chpad),cv::Scalar(0,0,255));      
                cv::putText(img, "Dist chpad: " + std::to_string(dist_chpad)
                , cv::Point(img.cols / 2,img.rows - 120), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0,0,255));
                cv::putText(img, "Aim direction chpad: " + std::to_string(aimDirection_chpad)
                , cv::Point(img.cols / 2,img.rows - 100), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0,0,255));  
            }

            cv::imshow("Image: ", img);
            // cv::imshow("Cone: ", img);
            // cv::imshow("Yellow Cone being thresholded: ", th_img);
            cv::waitKey(5);
        }        
        
        // Send message to another microservice
        cluon::data::TimeStamp sampleTime;

        opendlv::logic::action::PreviewPoint pPtmessage;
        pPtmessage.distance(dist_target);
        od4.send(pPtmessage, sampleTime, 0);
        pPtmessage.distance(dist_obs);
        od4.send(pPtmessage, sampleTime, 1);
        pPtmessage.distance(dist_chpad);
        od4.send(pPtmessage, sampleTime, 2);

        opendlv::logic::action::AimDirection aDirmessage;
        aDirmessage.azimuthAngle(aimDirection_target);
        od4.send(aDirmessage, sampleTime, 0);
        aDirmessage.azimuthAngle(aimDirection_obs);
        od4.send(aDirmessage, sampleTime, 1);
        aDirmessage.azimuthAngle(aimDirection_chpad);
        od4.send(aDirmessage, sampleTime, 2);

        // Estimate whether too close to ball position here
        opendlv::logic::sensation::RewardRecord rRewardmessage;
        if ( taskCompleted ){   
            isCloseToBall = false;
            nTooCloseToBallCount = 0;
            ball_Count = 0.0f;
            closeBallStartTime = std::chrono::high_resolution_clock::now();
            closeBallEndTime = std::chrono::high_resolution_clock::now();
        
            isCloseToStaticObs = false;
            nTooCloseToStaticObsCount = 0;
            staticObs_Count = 0.0f;
            closeStaticObsStartTime = std::chrono::high_resolution_clock::now();
            closeStaticObsEndTime = std::chrono::high_resolution_clock::now();  
        }
        if ( dist_obs > -1.0f ){      
            if ( cur_pos.x == -4.0 || cur_pos.y == -4.0 || ball_pos.x == -4.0 || ball_pos.y == -4.0 ){
                float dist = std::sqrt(std::pow(cur_pos.x - ball_pos.x,2) + std::pow(cur_pos.y - ball_pos.y,2));
                if ( dist <= 0.05f ){
                    if ( isCloseToBall == false ){
                        std::cout << "Too close to the ball!!" << std::endl;
                        auto closeBallStartTime = std::chrono::high_resolution_clock::now();
                        isCloseToBall = true;
                        nTooCloseToBallCount += 1;
                    }
                }            
                else if ( isCloseToBall ){
                    closeBallEndTime = std::chrono::high_resolution_clock::now();
                    const std::chrono::duration<double> elapsed = closeBallEndTime - closeBallStartTime;
                    auto start_time_t = std::chrono::system_clock::to_time_t(
                        std::chrono::time_point_cast<std::chrono::system_clock::duration>(closeBallStartTime)
                    );
                    auto end_time_t = std::chrono::system_clock::to_time_t(
                        std::chrono::time_point_cast<std::chrono::system_clock::duration>(closeBallEndTime)
                    );
        
                    std::cout <<" Close ball with start time: " << std::ctime(&start_time_t) << std::endl;
                    std::cout <<" , close ball end time: " << std::ctime(&end_time_t) << std::endl;
                    std::cout <<" , close ball current elapsed: " << elapsed.count() << " seconds(s)" << std::endl;

                    ball_Count += elapsed.count();
                    std::cout <<" , close ball average elapsed: " << ball_Count / nTooCloseToBallCount << " seconds(s)" << std::endl;
                    std::cout <<" , so far has close to ball for " << nTooCloseToBallCount << " times" << std::endl;

                    isCloseToBall = false;
                }   
            }            
        }
        rRewardmessage.too_close_ball_timer(ball_Count / nTooCloseToBallCount);
        rRewardmessage.too_close_ball_count(nTooCloseToBallCount);

        // Estimate whether too close to some obstacles
        if ( (front <= 0.05f || rear <= 0.05f || left <= 0.05f || right <= 0.05f) ){
            if ( isCloseToStaticObs == false ){
                std::cout << "Too close to static obstacles!!" << std::endl;
                std::cout << "Front: " << front << ", Rear: " << rear << ", Left: " << left << ", Right: " << right << std::endl;
                closeStaticObsStartTime = std::chrono::high_resolution_clock::now();
                isCloseToStaticObs = true;
                nTooCloseToStaticObsCount += 1;
            }
        }
        else if ( isCloseToStaticObs ){
            closeStaticObsEndTime = std::chrono::high_resolution_clock::now();
            const std::chrono::duration<double> elapsed = closeStaticObsEndTime - closeStaticObsStartTime;
            auto start_time_t = std::chrono::system_clock::to_time_t(
                std::chrono::time_point_cast<std::chrono::system_clock::duration>(closeStaticObsStartTime)
            );
            auto end_time_t = std::chrono::system_clock::to_time_t(
                std::chrono::time_point_cast<std::chrono::system_clock::duration>(closeStaticObsEndTime)
            );

            std::cout <<" Close static Obs with start time: " << std::ctime(&start_time_t) << std::endl;
            std::cout <<" , static obs end time: " << std::ctime(&end_time_t) << std::endl;
            std::cout <<" , current static obs elapsed: " << elapsed.count() << " seconds(s)" << std::endl;

            staticObs_Count += elapsed.count();
            std::cout <<" , average static obs elapsed: " << staticObs_Count / nTooCloseToStaticObsCount << " seconds(s)" << std::endl;
            std::cout <<" , so far has close to static obs for " << nTooCloseToStaticObsCount << " times" << std::endl;

            isCloseToStaticObs = false;
        }
        rRewardmessage.too_close_staticobs_timer(staticObs_Count / nTooCloseToStaticObsCount);
        rRewardmessage.too_close_staticobs_count(nTooCloseToStaticObsCount);

        // Find out the target found timer   
        if ( cur_pos.x != -4.0 && cur_pos.y != -4.0 ){    
            float dist_ch = std::sqrt(std::pow(cur_pos.x - chpadx,2) + std::pow(cur_pos.y - chpady,2));
            if ( dist_ch <= 0.10f ){
                isChpadFound = 1;
            }
            else{
                isChpadFound = 0;
            }
            rRewardmessage.target_found_count(nTargetFoundTimer);
            rRewardmessage.is_chpad_found(isChpadFound);
            // std::cout << "Target found: " << nTargetFoundTimer << ", is Chpad found: " << isChpadFound << std::endl;
        }
        od4.send(rRewardmessage, sampleTime, 0);
    }

    retCode = 0;
     return retCode;
 } 