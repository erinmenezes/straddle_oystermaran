

import cv2
import os


def key_fn(filename): # sorts files in folder based on count
    splits = filename.split("_")
    if splits[0][:5] == "image":
        image_count = int(splits[0][5:])
        return image_count 
    return -1


def createVideo(videoName, images_folder, fps=29, frame_size=(640, 480)):
    video_filename = videoName
    fourcc = cv2.VideoWriter_fourcc(*"mp4v")

    os.chdir("/home/emenezes/oyster_sim/arucoTesting/test_images/")
    print(os.listdir("/home/emenezes/oyster_sim/arucoTesting/test_images/"))

    files = os.listdir(images_folder)
    out = cv2.VideoWriter(video_filename, fourcc, fps, frame_size)

    sortedFiles = sorted(files, key=key_fn)

    for filename in sortedFiles:
        frame = cv2.imread(os.path.join(images_folder,filename))
        out.write(frame)

    out.release()
    print("video ", videoName, "created")




def extract_frames(video_path, output_folder, frame_interval=1): # from google ai overview
    """
    Extracts frames from a video at a specified interval and saves them as images.

    Args:
        video_path (str): Path to the input video file.
        output_folder (str): Path to the folder where extracted frames will be saved.
        frame_interval (int): Interval between extracted frames (e.g., 1 for every frame, 10 for every 10th frame).
    """
    video_capture = cv2.VideoCapture(video_path)

    os.makedirs(output_folder, exist_ok=True)

    frame_count = 0
    saved_frame_count = 0

    while True:
        success, frame = video_capture.read()
        if not success:
            break

        if frame_count % frame_interval == 0:
            output_path = f"{output_folder}/frame_{saved_frame_count:04d}.jpg"
            cv2.imwrite(output_path, frame)
            saved_frame_count += 1

        frame_count += 1

    video_capture.release()
    print(f"Extracted {saved_frame_count} frames to {output_folder}")

# example usage
# createVideo("BasketPushTest2.mp4", "BasketPushTest2")
# createVideo("BasketPushTest3.mp4", "BasketPushTest3")

# extract_frames("/home/emenezes/oyster_sim/arucoTesting/test_images/BasketPushTest2.mp4", "/home/emenezes/oyster_sim/arucoTesting/test_images/test2")