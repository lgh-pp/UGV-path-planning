       clc;
       clear all;
       Dimension=20;  % the number of waypoints  20 30 40
       TrialTimes=20; 
       SwarmSize=50;
       TaskNumber=6;
       AlgorithmName={'ASCSO'};
       for  Task=1:TaskNumber
        %% Path plannning
        PathPlanning(SwarmSize,Dimension,Task,AlgorithmName,TrialTimes); 
        %% plot
        pathplot(Dimension,Task,AlgorithmName);
        plotConvergence(Task,Dimension,AlgorithmName);
       end