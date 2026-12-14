function check_landing_animation(rocket)
%CHECK_LANDING_ANIMATION Verify export and sample three frames of a solved run.
% Run after an entry script has produced rocket. Outputs go to outputs/.
folder = fullfile(fileparts(fileparts(mfilename('fullpath'))),'outputs');
filename = fullfile(folder,'landing_preview.mp4');
fps = 6;
lastwarn('');
generate_landing_animation(rocket,filename=filename,fps=fps, ...
    playback_speed=rocket.tof_final*rocket.TU/2);
[message,~] = lastwarn;
assert(isempty(message),'Animation export issued a warning: %s',message);
video = VideoReader(filename);
assert(video.Width==1920 && video.Height==1080 && abs(video.FrameRate-fps)<0.01);
% Two seconds of motion, the touchdown sample, and a 1.5 s hold.
assert(abs(video.Duration-(2+1/fps+1.5)) <= 1/fps);
names = ["start","mid","touchdown"];
for j=1:3
    video.CurrentTime = j-1;
    imwrite(readFrame(video),fullfile(folder,"landing_"+names(j)+".png"));
end
fprintf('Verified %.2f s at %g fps, %d x %d. Preview: %s\n', ...
    video.Duration,video.FrameRate,video.Width,video.Height,filename);
end
