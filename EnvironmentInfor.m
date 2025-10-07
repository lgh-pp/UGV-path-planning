function [Task,Threat,Obstacle,MovingObstacle]=EnvironmentInfor(CaseNum)
switch CaseNum
    case 1
        Task=[
            10, 16, 80, 95, 100, 100;
            ]; % start point (x, y), target point (x, y), the terrain (x, y)
         Threat=[];
         Obstacle=[27, 68, 8; 
                  17, 40, 11;
                  60, 85, 12; 
                  41, 26, 9]; % center (x, y) radius
         MovingObstacle=[];
    case 2
         Task=[
               10, 16, 80, 95, 100, 100;
               ]; % start point (x, y), target point (x, y), the terrain (x, y)
         Threat=[];
         Obstacle=[27, 68, 8;
                  17, 40, 11; 
                  45, 52, 11;
                  60, 85, 12;  
                  41, 26, 9]; % center (x, y) radius
         MovingObstacle=[];
    case 3
         Task=[15, 15, 150, 170, 200, 200;];

         Threat=[];
         Obstacle=[120, 36, 16; 
                   50, 40, 18;
                   65, 95, 24;
                   85, 120, 25;
                   110, 145, 17;
                   160, 120, 20; 
                   140, 60, 20;];
         MovingObstacle=[];
    case 4

        Task=[5, 10, 93, 98, 100, 100;
            ];
        Threat=[17, 40, 11; 85, 70, 10;];
        Obstacle=[45, 52, 11;  
                  41, 26, 9;
                  27, 68, 10; 
                  60, 85, 14;  
                  70, 50, 8; 
                  75, 25, 10 ];
        MovingObstacle=[];
      case 5
        Task=[0, 0, 100, 100, 100, 100;
            ];
        Threat=[100, 70, 20; 50, 36, 11];
        Obstacle=[30, 20, 10; 
               50, 15, 21;
               65, 55, 10; 
               0, 24, 17;
               50, 80, 27;
               75, 90, 10];
        MovingObstacle=[]; 
     case 6
        Task=[15, 15, 180, 190, 200, 200;
            ];
        Threat=[95, 20, 15; 135, 160, 16];
        Obstacle=[70, 60, 15;
               120, 36, 16;
               50, 40, 22; 
               75, 100, 24; 
               100, 130, 25; 
               160, 120, 20; 
               140, 60, 20;  
               170, 160,10];
        MovingObstacle=[];
end
