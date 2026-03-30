#include <franka/exception.h>
#include <franka/robot.h>
#include <franka/gripper.h>
#include <cmath>
#include <iostream>
#include <string>
#include <thread>

struct Vektor{
    double x;
    double y;
};

struct VolumeEntry{
  double volume;
  double angle; 
};

struct Drink{
  double drinkOrder[];
  double VolumeOrder[];
};

//DrinkList
Drink OrangeJuice={[0],[100]};
Drink Water={[1],[100]};
Drink MixedTest={[0,1],[100,100]};
std::array<int, 3> drinkList={OrangeJuice,Water,MixedTest}; //init Drinks, 


franka::Robot robot;
franka::Gripper gripper;
int containerAmount; 
double radialStep=M_PI/10;
double containerSize=0.05;// width in meter
double containerWall=0; // Container Thickness of the walls 
double containerHeight = 0.1; //Height of the Container
int currentPosition=0; //from 0 to 11 (container Amount plus one)
int grabbedContainer=-1;

std::array<double, 7> fillLevel={};
std::array<double, 7> idlePosition={0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4};

const int aufloesung=200;
std::array<VolumeEntry, aufloesung> volumeList={};


int initPanda(std::String IpArm,std::String IpGripper,int containerCount){
    TODO:// Check if pointer string is need or not !!!!!!!!!!!!!!!!!!!!!!!!

    initVolumeList(containerHeight-*containerWall,containerSize-(2*containerWall)); // int the Lookuptable of the Volume and Angle

    // Init the robot with a given IP-Adress and set it to a predefined start position
     try {
    franka::Robot tmpArm(IpArm);
    franka::Gripper tmpGripper(IpGripper);

    containerAmount=containerCount;
    gripper=tmpGripper;
    robot=tmpArm;
    setDefaultBehavior(robot);

     // First move the robot to a suitable joint configuration
    std::array<double, 7> q_goal = {idlePosition};
    MotionGenerator motion_generator(0.5, q_goal);
    std::cout << "WARNING: This will move the robot! "
              << "Please make sure to have the user stop button at hand!" << std::endl
              << "Press Enter to continue..." << std::endl;
    std::cin.ignore();
    robot.control(motion_generator);
    currentPosition=floor((containerAmount+1)/2);
    UpdateAllFillevels();
    std::cout << "Finished moving to initial joint configuration." << std::endl;
    // Set additional parameters always before the control loop, NEVER in the control loop!
    // Set collision behavior.
    std::cout << "Setting standard Collision Behavior." << std::endl;
    robot.setCollisionBehavior(
        {{20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}}, {{20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}},
        {{20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}}, {{20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}},
        {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}}, {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}},
        {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}}, {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}});
    std::cout << "Finished setting standard Collision Behavior." << std::endl;
    std::cout << "Start to Check the maximum Gripping width." << std::endl;
    gripper.homing()
    franka::GripperState gripper_state = gripper.readOnce();
    if (gripper_state.max_width < containerSize) {
      std::cout << "Object is too large for the current fingers on the gripper." << std::endl;
      return -1;
    }
    std::cout << "Finished Checking the maximum Gripping width." << std::endl;


    } catch (const franka::Exception& e) {
        std::cout << e.what() << std::endl;
        return -1;
      }
        std::cout << "Finished init." << std::endl;
        return 0;
}

int changeAngles(std::array<double, 7> desiredAngle){
    try {

        std::array<double, 7> initial_position;
        std::array<bool, 7> status={};
        std::array<double, 7> deltaAngles={};
        double time = 0.0;

        // control loop of the robot
        TODO://Maybe in eckige klammer auch die arrays!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
        robot.control([&initial_position, &time](const franka::RobotState& robot_state,
                                                 franka::Duration period) -> franka::JointPositions {
          // save the starting positions of the robot
          time += period.toSec();
          if (time == 0.0) {
            initial_position = robot_state.q_d;
          }

        for (int i = 0; i < 7; i++){
            // If angle is used
            if(desiredAngle[i]!=0){
                // If delta Angle is already at it desired point
                if(deltaAngles[i]<desiredAngle[i]){
                    // The Four in the formular defines the smoothness of the movement (max speed)
                    deltaAngles[i]=(desiredAngle[i]/2)*(1-std:cos((2*M_PI)/(4*desiredAngle[i])*time));
                }else{
                    // Set delta Angle to the desired position
                    delta_Angles[i]=desiredAngle[i];
                    // set Axis to finished flag
                    status[i]=1;
                }
            }else{
                // if no movement is desired, status flag is set
                status[i]=1;
            }
        }
         
         // Set Angles to Joints
          franka::JointPositions output = {{initial_position[0]+ deltaAngles[0],
                                            initial_position[1]+ deltaAngles[1],
                                            initial_position[2]+ deltaAngles[2],
                                            initial_position[3]+ deltaAngles[3],
                                            initial_position[4]+ deltaAngles[4],
                                            initial_position[5]+ deltaAngles[5],
                                            initial_position[6]+ deltaAngles[6]}};
          
        // check if something is not finished
          for (int i = 0; i < 7; i++)
          {
            if (status[i]==0){
                return output;
            }
          }
        // is finished  
        std::cout << std::endl << "Finished motion." << std::endl;
        return franka::MotionFinished(output);
        });

    } catch (const franka::Exception& e) {
        std::cout << e.what() << std::endl;
        return -1;
      }
     return 0;
}

int grabObject(){
TODO: // need to calculate new impedances

     try {
    changeAngles({0,0,0,0,0,0,0})// TODO: find the best position to grab Object 
   
    // Grasp the object.
    if (!gripper.grasp(containerSize, 0.1, 60)) {
      std::cout << "Failed to grasp object." << std::endl;
      return -1;
    }
    // Wait 3s and check afterwards, if the object is still grasped.
    std::this_thread::sleep_for(std::chrono::duration<double, std::milli>(2));
    gripper_state = gripper.readOnce();
    if (!gripper_state.is_grasped) {
      std::cout << "Object lost." << std::endl;
      return -1;
    }

    changeAngles({0,0,0,0,0,0,0})// TODO: move back to predefined positions 
    grabbedContainer=currentPosition
    } catch (franka::Exception const& e) {
        std::cout << e.what() << std::endl;
        return -1;
      }
      return 0;

}

int releaseObject(){
  TODO://Reset all impedences
     try {
        changeAngles({0,0,0,0,0,0,0})// TODO: find the best position to release the Object 
        std::cout << "Grasped object, will release it now." << std::endl;
        gripper.stop();
        changeAngles({0,0,0,0,0,0,0})// TODO: move back to predefined positions 
        grabbedContainer=-1
      } catch (franka::Exception const& e) {
        std::cout << e.what() << std::endl;
        return -1;
      }
      return 0;
}

int pourLiquid(double wantedAmount){
  std::array<double, 2> pourParam={};
   try {
    changeAngles({0,0,0,0,0,0,0})// TODO: find the best position to Pour a liquid
    std::cout << "Ready to Pour." << std::endl;
    pourParam =calculatePourParam(wantedAmount);
    changeAngles({0,0,0,0,0,0,pourParam[1]})// TODO: start Pouring angle
    std::cout << "Pouring." << std::endl;
    std::this_thread::sleep_for(std::chrono::duration<double, std::milli>(pourParam[0]));// Wait 3s
    changeAngles({0,0,0,0,0,0,0})// TODO: Stop pouring angle
    std::cout << "StoppedPouring." << std::endl;
    changeAngles({0,0,0,0,0,0,0})// TODO: move back to predefined positions 
  } catch (franka::Exception const& e) {
    std::cout << e.what() << std::endl;
    return -1;
  }
  return 0;
}

int calculateFillLevel(){
 //TODO: Do some Fancy Senor Stuff
}

int moveToSensorPosition(){
     try {
        changeAngles({0,0,0,0,0,0,0})// TODO: find the best position messure the Sensor Data
        fillLevel[currentPosition]=calculateFillLevel();
        changeAngles({0,0,0,0,0,0,0})// TODO: Go back to Area
        std::cout << "Fill Level Updated." << std::endl;
      } catch (franka::Exception const& e) {
        std::cout << e.what() << std::endl;
        return -1;
      }
      return 0;
}

int UpdateAllFillevels(){
    std::array<double, 7> q_goal = {idlePosition};
    // ensure middle position
    MotionGenerator motion_generator(0.5, q_goal);
    robot.control(motion_generator);

    // go to first Container
    changeAngles({-currentPosition*radialStep,0,0,0,0,0,0});
    currentPosition=0;

    //check every container and move to the next one 
    for (int i = 0; i < containerAmount+1; i++)
    {
        moveToSensorPosition();
        if(i<containerAmount){
         changeAngles({radialStep,0,0,0,0,0,0});
         currentPosition++;
         }
    }
    // go back to the idle position
        changeAngles({-(containerAmount/2)*radialStep,0,0,0,0,0,0});
        currentPosition=containerAmount/2;
        std::cout << "All Fill Level Updated." << std::endl;
    
}

double calculatePourParam (double wantedAmount){
  //calculate the Angle and the time which is needed to get it
  double currentVolume=2*M_PI*((containerSize/2)-containerWall)*(fillLevel[grabbedContainer]-containerHeight);//2*pi*r*h Volume
  double timePerVolume=2; // time for 1ml in ms
  double angleMax;
  double time;
 
 time=floor((currentVolume-wantedAmount)*timePerVolume);
 
  for i=0;i<aufloesung;i++{
    if(currentVolume-wantedAmount>volumeList[i].volume){
      angleMax=(volumeList[i-1].angle+volumeList[i].angle)/2
      break;
    }
  }

return ([time,angleMax]);
}

int moveToPosition(int posID){
  // Should only Move if it is in a predefined position above containers 
  try {
    double deltaAngle=(ÜposID-currentPosition)*radialStep
    changeAngles({deltaAngle,0,0,0,0,0,0})// TODO: check if delta angle is in the right spot 
    std::cout << "Moved to position: " << posID <<std::endl;
    currentPosition=posID;
  } catch (franka::Exception const& e) {
    std::cout << e.what() << std::endl;
    return -1;
  }
  return 0;
}

void initVolumeList (double hoehe,double breite){
    double radius=breite/2;
    Vektor v3;
    Vektor v4;
    Vektor p;    
    double scale;
    double tmpVolumen;
    double vecAbs;
    double stepSize=M_PI_2/aufloesung;

   

    std::cout <<stepSize<< std::endl;
    for (double i=0;i<aufloesung;i++){
        

        v3.x=-std::sin(-i*stepSize)*hoehe;
        v3.y=std::cos(-i*stepSize)*hoehe;
        
        v4.x=std::cos(-i*stepSize)*breite-std::sin(-i*stepSize)*hoehe;

        v4.y=std::sin(-i*stepSize)*breite+std::cos(-i*stepSize)*hoehe;

        //std::cout <<i<<" "<< v4.x <<" "<< v4.y << std::endl;

        if(v4.y>0){
            p.y=v4.y;
            scale=v4.y/v3.y;
            p.x=scale*v3.x;
            
            vecAbs=sqrt(pow(p.x,2)+pow(p.y,2));
            tmpVolumen=pow(radius,2)*M_PI*hoehe-pow(radius,2)*0.5*M_PI*(hoehe-vecAbs);
        }else{
            Vektor tmp;
            tmp.x=v4.x-v3.x;
            tmp.y=v4.y-v3.y;
            p.y=v4.y;
            scale=v4.y/tmp.y;
            p.x=scale*tmp.x;
            
            p.x=tmp.x-p.x;
            p.y=tmp.y-p.y;
            vecAbs=sqrt(pow(p.x,2)+pow(p.y,2));
            tmpVolumen=hoehe*(pow(radius,2)*std::acos((radius-vecAbs)/radius)-(radius-vecAbs)*sqrt(2*radius*vecAbs-pow(vecAbs,2)));
            tmpVolumen=tmpVolumen/2;
        
        }
        volumeList[i].volume=tmpVolumen*1000000; // Volumen in cm^3=ml umrechnen
        volumeList[i].angle=i*stepSize; //in Rad speichern
        
       // std::cout <<volumeList[i].volume<<" cm^3   "<< "Alpha: "<<volumeList[i].angle<<" "<<flag<<std::endl;
       
    }
}

int getDrink(int DrinkID){
  Drink chosenDrink=drinkList[DrinkID];
  for (int i = 0; i < sizeof(chosenDrink)/sizeof(*chosenDrink); i++){
    if(volumeList[chosenDrink.drinkOrder[i]]<(chosenDrink.VolumeOrder[i]+100))//+100ml as buffer
    {
      return -1;
    }
  }


  // loop through all steps
  for (int i = 0; i < sizeof(chosenDrink)/sizeof(*chosenDrink); i++){
    moveToPosition(chosenDrink.drinkOrder[i]); //GoTo the drink
    grabObject(); //Grab the Container
    moveToPosition(containerAmount/2); // GoTo the middle to pour it 
    pourLiquid(chosenDrink.VolumeOrder[i]); //Pour desired Amount
    moveToPosition(chosenDrink.drinkOrder[i]); //Go back to the start drink Location
    releaseObject(); //Release the container
    moveToSensorPosition(); //Update the Volume after the container was poured
  }
  moveToPosition(containerAmount/2); //Go back to the middle
  grabObject(); //Get finished Drink
  changeAngles([0,0,0,0,0,0,0]);//TODO: find best pickup position
  releaseObject(); //Release Finished Drink
  changeAngles([0,0,0,0,0,0,0]);//TODO: Go back to middle positon reversed change angle from 2 lines above

  return 0;
}


