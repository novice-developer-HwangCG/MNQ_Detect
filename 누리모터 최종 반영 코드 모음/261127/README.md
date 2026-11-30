build 방법

1. 빌드 파일이 아닌 곳에서 작업할 경우
cd ~/pico/nuri_project

기본
make
* 주의점 : def값이 Nuri motor 모델 2번이니 그냥 make만 치면 2번 모델로 각도 값이 셋팅 되니 유의 할 것

모터 모델 변경
make nm=5
* nm=1(06-1), nm=2(05F), nm=3(05L), nm=4(06-3), nm=5(06-2)

1-1. 제대로 모터 모델 번호에 맞게 빌드가 되었는지 확인 하는 방법
 grep '^NURI_MODEL:' CMakeCache.txt

 5번 모델로 build 하였다면 'NURI_MODEL:UNINITIALIZED=5'라고 떠야함

2. build 디렉터리에서 작업할 경우
cd ~/pico/nuri_project/build

cmake .. -DNURI_MODEL=5
* '-DNURI_MODEL=5' 값 모터 모델에 맞춰 변경하여 build

make -j$(nproc)
