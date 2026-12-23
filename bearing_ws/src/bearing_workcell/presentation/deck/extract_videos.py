"""완성된 PPT 안의 영상 3개를 videos/로 꺼낸다. 사용법: python3 extract_videos.py 발표_v5_10분.pptx"""
import os
import sys
import zipfile

NAMES = {
    "ppt/media/media-4-1.mp4": "최종시연_나란히_38초.mp4",
    "ppt/media/media-6-1.mp4": "디지털트윈_최종공정_8배속_33초.mp4",
    "ppt/media/media-10-1.mp4": "3가지비교_나란히_38초.mp4",
}
os.makedirs("videos", exist_ok=True)
with zipfile.ZipFile(sys.argv[1]) as z:
    for src, dst in NAMES.items():
        with open(os.path.join("videos", dst), "wb") as f:
            f.write(z.read(src))
        print(dst)
