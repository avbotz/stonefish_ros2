.. _sensors:

=======
Sensors
=======

The *Stonefish* library implements a wide range of sensor simulations. Each of the sensors produces a specific output, that can be retrieved. The *stonefish_ros2* package implements automatic allocation of publishers and generation of appropriate messages, published when the new sensor data is available. The only definition that the user has to add to the standard definiton of a sensor, to use this functionality, is the name of the topic used by the publisher:

.. code-block:: xml

    <sensor name="..." type="...">
        <!-- standard sensor definitions -->
        <ros_publisher topic="/topic_name"/>
    </sensor>

The appropriate message or group of messages is published for each of the sensors. For some of them there is a secondary optional topic that can be specified after the standard topic, using an attribute name given below.

Moreover, an additional functionality is available - an automatically generated service to enable and disable the sensor, for example, to get better performance when all sensors are not needed at the same time. A topic used by the service has to be given as follows:

.. code-block:: xml

    <sensor name="..." type="...">
        <!-- standard sensor definitions -->
        <!-- ros_publisher definition -->
        <ros_service set_enabled="/service_name"/>
    </sensor>

The above service is of type ``std_srvs::srv::SetBool``. A sensor with such a service starts disabled, unless the optional attribute ``enabled`` is ``true``.

The messages of the joint and link sensors are stamped with the time at which the measurement was taken. For a sensor defined with a ``latency`` it is earlier than the time of publishing, like for a real device that reports the time of validity of its data.

Joint sensors
=============

Rotary encoder
--------------

Message type: ``sensor_msgs::msg::JointState``

Force-torque (6-axis)
---------------------

Message type: ``geometry_msgs::msg::WrenchStamped``

Link sensors
============

Accelerometer
-------------

Message type: ``geometry_msgs::msg::AccelWithCovarianceStamped``

Gyroscope
---------

Message type: ``geometry_msgs::msg::TwistWithCovarianceStamped``

IMU
---

Message type: ``sensor_msgs::msg::Imu``

The orientation is that of the frame of the sensor in the north-east-down world frame. With the optional attribute ``enu`` of the ``ros_publisher`` tag it is given in the east-north-up frame, as REP 103 has it; the frame of the sensor is the one defined by its ``origin``. The ``frame_id`` of the message is the name of the sensor, unless defined by the attribute of this name.

.. code-block:: xml

    <sensor name="..." type="imu">
        <!-- standard sensor definitions -->
        <ros_publisher topic="/imu/data" enu="true" frame_id="imu_link"/>
    </sensor>

Odometry
--------

Message type: ``nav_msgs::msg::Odometry``

GPS
---

Message type: ``sensor_msgs::msg::NavSatFix``

Doppler velocity log (DVL)
--------------------------

Message type: ``stonefish_ros2::msg::DVL``

The message contains the state of the four beams: the measured range and velocity along the beam, or a negative range and covariance if the beam did not return a usable echo. Without a bottom lock (less than three valid beams) the velocity is zero, and the altitude and the diagonal of the velocity covariance are set to -1.

Second message type (*altitude_topic*): ``sensor_msgs::msg::Range``

Third message type (*velocity_topic*): ``geometry_msgs::msg::TwistWithCovarianceStamped``, published only with a bottom lock

Each of the topics is optional. The second and the third message, which are of the types that state estimators and drivers of real devices use, can be adjusted with optional attributes of the ``ros_publisher`` tag: their ``frame_id``, the least variance of the velocity that is reported (``min_velocity_variance``), and whether the altitude is, like the velocity, only published with a bottom lock (``only_bottom_lock``).

.. code-block:: xml

    <sensor name="..." type="dvl">
        <!-- standard sensor definitions -->
        <ros_publisher velocity_topic="/dvl/velocity" altitude_topic="/altitude" frame_id="dvl_link" min_velocity_variance="0.0001" only_bottom_lock="true"/>
    </sensor>

Pressure
--------

Message type: ``sensor_msgs::msg::FluidPressure``

INS
---

Message type: ``stonefish_ros2::msg::INS``

Second message type (*odometry_topic*): ``nav_msgs::msg::Odometry``

Multi-beam
----------

Message type: ``sensor_msgs::msg::LaserScan``

Second message type (*pcl_topic*): ``sensor_msgs::msg::PointCloud2``

Profiler
--------

Message type: ``sensor_msgs::msg::LaserScan``

Vision sensors
==============

Color, depth and segmentation cameras whose images nobody subscribes to, in any ``image_transport`` transport, are turned off (checked every 0.5 s), so that they are not rendered; their ``camera_info`` keeps being published at their rate. While a segmentation camera is used, all of them are on, as it is rendered together with the camera it is paired with. A camera turned off through its ``set_enabled`` service stays off.

Color camera
------------

Message type: ``sensor_msgs::msg::Image``

Second message type: ``sensor_msgs::msg::CameraInfo``

The camera info contains the distortion coefficients of the lens, if they were defined for the camera. A real camera that streams compressed video delivers images with compression artifacts. To reproduce them, the optional attribute ``jpeg_quality`` (1-100) of the ``ros_publisher`` tag makes every image go through JPEG compression and back before it is published, with the 4:2:2 chroma subsampling used by cameras streaming MJPEG. It is done in the thread that publishes the images.

.. code-block:: xml

    <sensor name="..." type="camera">
        <!-- standard sensor definitions -->
        <ros_publisher topic="/camera" jpeg_quality="60"/>
    </sensor>

Depth camera
------------

Message type: ``sensor_msgs::msg::Image``

Second message type: ``sensor_msgs::msg::CameraInfo``

Optical flow camera
-------------------

Message type: ``sensor_msgs::msg::Image``

Second message type: ``sensor_msgs::msg::CameraInfo``

Third message type: ``sensor_msgs::msg::Image``

Thermal camera
--------------

Message type: ``sensor_msgs::msg::Image``

Second message type: ``sensor_msgs::msg::CameraInfo``

Third message type: ``sensor_msgs::msg::Image``

Segmentation camera
-------------------

Message type: ``sensor_msgs::msg::Image``

Second message type: ``sensor_msgs::msg::CameraInfo``

Third message type: ``sensor_msgs::msg::Image``

Fourth message type: ``vision_msgs::msg::LabelInfo``, latched on ``<topic>/label_info``. It names the object (entity, sensor, actuator or communication device) drawn with each pixel value of the image; 0 is the background and ``ocean_particles`` marks the marine snow. It is published again whenever objects are added.

Fifth message type (*boxes_topic*): ``vision_msgs::msg::Detection2DArray``

The fifth message holds the bounding boxes of the objects visible in the image, named like in the label info message, e.g., to annotate the images of a paired color camera for training of object detectors. Objects with fewer visible pixels than the optional attribute ``boxes_min_pixels`` are left out.

.. code-block:: xml

    <sensor name="..." type="segmentation">
        <!-- standard sensor definitions -->
        <paired_camera name="..."/>
        <ros_publisher topic="/segmentation" boxes_topic="/segmentation/boxes" boxes_min_pixels="50"/>
    </sensor>

Event-based camera
------------------

Message type: ``stonefish_ros2::msg::EventArray``

Forward-looking sonar (FLS)
---------------------------

Message type: ``sensor_msgs::msg::Image``

Second message type: ``sensor_msgs::msg::Image``

Mechanical scanning imaging sonar (MSIS)
----------------------------------------

Message type: ``sensor_msgs::msg::Image``

Second message type: ``sensor_msgs::msg::Image``

Side-scan sonar (SSS)
---------------------

Message type: ``sensor_msgs::msg::Image``

Second message type: ``sensor_msgs::msg::Image``

