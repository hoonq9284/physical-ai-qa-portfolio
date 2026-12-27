# 웹 서버의 이미지 버전을 고정한다. 로봇 프로그램은 이 이미지에 설치하지 않는다.
FROM nginx@sha256:d7651a0bea498cc758e97b83fd83bfd43971169f4a5ef8009ccda1cec48813e7
# 요청 전달 규칙과 화면 파일을 복사한다. 소스 변경 뒤 실행 화면에 반영하려면 다시 빌드한다.
COPY services/dashboard/default.conf /etc/nginx/conf.d/default.conf
COPY pages/ /usr/share/nginx/html/
