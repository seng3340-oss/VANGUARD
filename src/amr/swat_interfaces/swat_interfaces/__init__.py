"""AMR 공통 메시지 7종과 상황 선포 서비스를 제공한다."""

from pkgutil import extend_path

# --symlink-install의 Python 소스와 설치 공간에 생성되는 msg, srv를 함께 찾는다.
__path__ = extend_path(__path__, __name__)
