# Poe section 1
# Authors: Julianne Lunsford, Jasmine Ni, and Jay Hong
# Robot completes the coarse within 28 seconds without running into any walls

# Library imports
from vex import *

#Brian should be defined by defult
brain = Brain()

#--------------------------Robot Configuration Code------------------------------------
rightMotor = Motor(Ports.PORT1, GearSetting.RATIO_18_1, False) #Right drivetrain motor
leftMotor = Motor(Ports.PORT2, GearSetting.RATIO_18_1, True) # Left drivetrain motor
#Set the leftMotor to revers so that when driving forward (or reverse) it turns in the same direction as the right motor
drivetrain = DriveTrain(leftMotor, rightMotor) #starts both motors simultaneously
liftMotor = Motor(Ports.PORT3, GearSetting.RATIO_18_1, False) #Lift drivetrain
inertial_1 = Inertial(Ports.PORT5) #Inertial motor
bumpSwitch = Bumper(brain.three_wire_port.a) #Bummper switch
#----------------------------------------------------------------------------------------

#-----------------------------Helper Functions-------------------------------------------
def bump():
    """
    Hold the program's execution until the button is pressed
    """
    while(bumpSwitch.pressing() == False):
        wait(10, MSEC) #Debounce the button (10 ms)

        brain.screen.set_cursor(1,1) #Place cursor in the upper left corner
        brain.screen.print("Press the button to start the program")
        pass

    brain.screen.clear_line(1) #clear the text on line one
    brain.screen.set_cursor(1,1) #Place cursor in the upper left corner
    brain.screen.print("Executed")
    wait(1, SECONDS) #Wait one second before proceeding

def inertialCalibration():
    """
    Calibrate the inertial sensor 
    A wait time of 2 seconds is required 
    This function should be called at the start of the program's execution
    """

    brain.screen.clear_screen() #clears the Brain's screen
    brain.screen.set_cursor(1,1) #place cursor in the upper left corner
    brain.screen.print("Calibrating the inertial sensor")
    brain.screen.set_cursor(2,1) #place the cursor in line two on the left
    brain.screen.print("Don't move the robot!")
    inertial_1.calibrate() #calibrating the inertial sensor

    wait(2, SECONDS) #wait fo the calibration to complete

    brain.screen.clear_line(1) #clear the text on row 1
    brain.screen.set_cursor(1,1)
    brain.screen.print("Inertail calibration competed")

def testInterial():
    """
    Test the interial sensor by having it display heading and total rotation data 
    Pressing the bump switch wil end the test
    """
    brain.screen.clear_screen
    while(bumpSwitch.pressing() == False):
        brain.screen.set_cursor(5,1)
        brain.screen.print("Heading:   " + str(inertial_1.heading()))
        brain.screen.set_cursor(6,1)
        brain.screen.print("Rotation:   " + str(inertial_1.rotation()))
        brain.screen.set_cursor(8,1)
        brain.screen.print("Press the bump switch to exit")
        if(bumpSwitch.pressing() == True):
            break
    brain.screen.clear_row(8)
    brain.screen.set_cursor(8,1)
    brain.screen.print("Inertail test terminated")

def driveStraightData(e):
    """
    1. Report position, rotation and error values to the screen while driving
    2. Parameters: e = error value (setpoint - rotation)
    """
    brain.screen.set_cursor(1,1) # set the cursor to the first row position one
    brain.screen.print("Position: " + str(leftMotor.position())) # Return the current position

    brain.screen.set_cursor(2,1) # set the cursor to the second row position one
    brain.screen.print("Rotation: " + str(inertial_1.rotation())) # Return the current rotation

    brain.screen.set_cursor(3,1) # set the cursor to the third row position one
    brain.screen.print("Error: " + str(e)) # Return the current error

def stopMotor():
    """
    Stop both motors at the same time
    """
    drivetrain.stop()
    wait(0.5, SECONDS) #Wait 0.5 second to allow the system to stabilize

def driveStraight(distance, setpoint, motorVelocity):
    """
    1. distance = distance to travel in inches
    2. setpoint = 0-degrees
    3. motorVelocity = the velocity of the motors (+) => forward, (-) => reverse
    """

    inertial_1.reset_rotation 

    #set the stopping mode for the motors
    leftMotor.set_stopping(COAST)
    rightMotor.set_stopping(COAST)



    Kp = 0.5   #proportional constant for driving straight
                #used to calculate the correction term to maintain course
                #if it is to small correction will occur slowly
                #if its to large over correction will occur
                #Determine the best value by iteratively testing

    wheelDiameter = 4 #Wheel diameter equals 4 inches

    #Calculate the distance in terms of encorder ticks (1 tick = 1 degree)
    #Distance(ticks) = (Distance in inches/Wheel Circumferance) * 360
    
    wheelCircumference = wheelDiameter * math.pi
    distance = (distance/wheelCircumference)*360

    leftMotor.set_position(0, DEGREES)
    rightMotor.set_position(0, DEGREES)

    #Drive forward if the morot velocity > 0
    if(motorVelocity > 0):
        #While loop tracks the distance traveled
        while(leftMotor.position() < distance):
            error = (setpoint - inertial_1.rotation()) #calculate the error
            correction = Kp * error #Motor velecity correction

            #correct motor velocitirs
            #if error > 0 => setpoint > rotation => drifting left
            #if error < 0 => setpoint < rotation => drifting right

            leftMotor.set_velocity((motorVelocity + correction), PERCENT)
            rightMotor.set_velocity((motorVelocity - correction), PERCENT)

            #spin motors
            drivetrain.drive(FORWARD)

            driveStraightData(error) #displays position, rotation, and error
        #stop the motors when the desired distance is reahced
        stopMotor()
    #drive straight in reverse if the motor velocity < 0 
    else:
        distance *= -1 #distance is equal to distance times -1
        #While loop tracks the distance traveled
        while(leftMotor.position() > distance):
            error = (setpoint - inertial_1.rotation()) #calculate the error
            correction = Kp * error #Motor velecity correction

            #correct motor velocitirs
            #if error > 0 => setpoint > rotation => drifting left
            #if error < 0 => setpoint < rotation => drifting right

            leftMotor.set_velocity((motorVelocity + correction), PERCENT)
            rightMotor.set_velocity((motorVelocity - correction), PERCENT)

            #spin motors
            drivetrain.drive(FORWARD)

            driveStraightData(error) #displays position, rotation, and error
        #stop the motors when the desired distance is reahced
        stopMotor()

def turnData(turnError, derivative):
    """
    Print the current heading, turning error, and the derivative values
    """

    brain.screen.set_cursor(1,1) # set the cursor to the first row position one
    brain.screen.print("Heading: " + str(inertial_1.heading())) # Return the current heading

    brain.screen.set_cursor(2,1) # set the cursor to the second row position one
    brain.screen.print("Error: " + str(abs(turnError))) # Return the current error

    brain.screen.set_cursor(3,1) # set the cursor to the third row position one
    brain.screen.print("Derivative: " + str(abs(derivative))) # Return the current derivative

def pointTurn(setPoint):
    """
    1. Perform a point turn using the intertial sensor and proportional and derivative control
    2. Argument: Desired heading (setPoint)
    """

    brain.screen.clear_screen() #Clear the brain'g screen

    #set stopping more for the turn 
    leftMotor.set_stopping(BRAKE)
    rightMotor.set_stopping(BRAKE)

    #calculate the difference between the setpoint and the current heading in order to determine the direction of turn
    difference = setPoint - inertial_1.heading()

    #want to minimize the amount of turn required
    if(setPoint > inertial_1.heading()):
        if(abs(difference) <= 180): 
            clockwise = True #turn clockwise
        else:
            clockwise = False #turn counterclockwise
    else:
        if(abs(difference) <= 180): 
            clockwise = False #turn counterclockwise
        else:
            clockwise = True #turn clockwise

    #define the Kp and Kd valuse for the clockwise and counterclockwise turns
    if(clockwise): #values if clockwise
        Kp = 0.075
        Kd = 0.003
        #0.09
        #0.04
    else: #values if counterclockwise
        Kp = 0.09
        Kd = 0.007

    #define maximum velocity and previous error terms
    maxVelocity = 50 # units = %
    previousError = 0.0 #error from the previous iteration of the control

    while(True):
        turnError = setPoint - inertial_1.heading()
        derivative = turnError - previousError

        #stop the motors and exit the control loop when the error and the derivative terms are sufficiently small 
        #to ensure that the setPoint was reached without oscillation

        if((abs(turnError) < 1) and (abs(derivative) < 0.2)):
            stopMotor() #stop the motors
            break #leave the loop

        #proportional and derivative correction values 
        turnCorrection = (Kp * turnError) + (Kd * derivative)

        #limit the corrective term to make sure we dont exceed 
        if(abs(turnCorrection) > 1):
            turnCorrection = 1 
        
        turnVelocity = turnCorrection * maxVelocity

        #set the motor velocities to turn in the correct directions


        if(clockwise): #turn clockwise
            leftMotor.set_velocity(turnVelocity)
            rightMotor.set_velocity(-1 * turnVelocity)
        else: #turn counterclockwise
            leftMotor.set_velocity(-1 * turnVelocity)
            rightMotor.set_velocity(turnVelocity)
        
        #spin the motors
        leftMotor.spin(FORWARD)
        rightMotor.spin(FORWARD)

        turnData(turnError, derivative) #print the heading, error, and derivative values
        
        previousError = turnError #update the previous error term

        wait(20, MSEC)
    wait(0.5, SECONDS)

def liftArm(motorVelocity, liftAngle):
    #configure the motor to hold its position
    liftMotor.set_stopping(HOLD)

    liftMotor.set_velocity(motorVelocity, PERCENT) #set lift arm motor velocity

    gearRation = 5 #60T to 12T
    motorAngularDisplacement = liftAngle * gearRation #calculate motor axle's angular dislacement
    #Spin motor forward for the given angular displacement in degrees
    liftMotor.spin_for(FORWARD, motorAngularDisplacement, DEGREES)
    wait(0.5, SECONDS)

def decelerate(initialVelocity):
    currentVelocity = initialVelocity
    errorVelocity = currentVelocity - 0
    while errorVelocity > 0:
        currentVelocity -= 1
    


    

#------------------------------------Define main() Function-------------------------------------
def main():

    """
    The main() function is the program that will be executed by the brain
    """
    bump() #Call bump funciton to execute the program
    inertialCalibration() # Callibrate the inertial sensor

    #driveStraight(80, 0, -90)
    #wait(60, SECONDS)
    driveStraight(85, 0, 90)
    liftArm(20, 40)
    driveStraight(6, 0, -50)
    pointTurn(90)
    driveStraight(59, 90, 65)
    pointTurn(49)
    driveStraight(5, 49, 85)
    liftArm(40, -37)
    liftArm(40, 90)
    pointTurn(136)
    driveStraight(7.5, 136, -75)
    pointTurn(90)
    driveStraight(25, 90, -75)

main()
