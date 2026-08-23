This is a PID line follower
This is version 2 of the line follower which will eventually become a high speed competition line follower with custom PCBs, better components and a 3D printed chassis.
An additional feature of this line follower is that it makes use of the onboard led matrix on the Arduino UNO R4 wifi to act as an indicator on which sensor is triggered, this can help in debugging. As of now this feature has some latency.

Here are some of the main components used you can see all of them in the BOM.csv file attached
1. Arduino UNO R4 wifi
2. Pololu QTRX-MD-8RC IR sensor array
3. TB6612FNG motor driver

Some of the components I was using broke while making this like the original TB6612 motor driver from pololu I was using and the overlander LiPo I was using
Both of these are difficult to source within my country so I'll have to order new parts internationally
I'm planning to create a version 3 soon with a better motor driver, silicone wheels, a new liPo battery, A smaller form factor board the arduino nano r4, a 3D printed chassis and much more
Version 4 will make the change of having a custom PCB too.

Here are some images of the robot:

<img width="1599" height="899" alt="WhatsApp Image 2026-08-23 at 17 24 18" src="https://github.com/user-attachments/assets/e4febe18-09f8-413c-bcbb-17ae39b5e462" />

<img width="1599" height="899" alt="WhatsApp Image 2026-08-23 at 17 24 33" src="https://github.com/user-attachments/assets/57296aec-2be6-44b6-a87e-c4c0c892ad21" />

<img width="1599" height="899" alt="WhatsApp Image 2026-08-23 at 17 24 59" src="https://github.com/user-attachments/assets/f08c4240-7401-43f2-8826-e8ce1598dee5" />
