"""ament_python으로 관제 노드와 ROS 2 메시지·서비스를 한 패키지에 설치한다."""

from pathlib import Path

from setuptools import Extension, setup
from setuptools.command.build_ext import build_ext


package_name = "vanguard_interface"
index = "share/ament_index/resource_index"
interfaces = Path(f"resource/rosidl_interfaces/{package_name}").read_text().splitlines()
dependencies = ("geometry_msgs", "service_msgs")


class BuildInterfaces(build_ext):
    """Jazzy의 rosidl 생성기를 setuptools의 확장 모듈 빌드 단계에서 실행한다."""

    def run(self):
        # colcon --symlink-install은 Python 원본을 링크하고 build_ext를 inplace로 호출한다.
        # 이때 소스 디렉터리에 생성물을 쓰면 다른 ROS 환경에서 빌드한 모듈이 섞인다.
        # 설치 공간에 생성한 msg/srv는 패키지의 extend_path를 통해 원본과 함께 읽힌다.
        if self.inplace:
            self.build_lib = self.get_finalized_command("develop").install_dir
            self.inplace = False
        super().run()

    def build_extensions(self):
        # 메타데이터를 읽는 colcon list 시점에는 의존 패키지가 설치되기 전일 수 있다.
        # 실제 확장 모듈을 빌드할 때만 공통 생성 규칙을 가져온다.
        from swat_interfaces.rosidl_build import generate_interfaces

        generate_interfaces(self, package_name, interfaces, dependencies)
        super().build_extensions()


setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    # 확장 모듈의 실제 C 소스는 빌드 단계에서 명세로부터 생성한다.
    ext_modules=[Extension(f"{package_name}.{package_name}_s__rosidl_typesupport_c", sources=[])],
    cmdclass={"build_ext": BuildInterfaces},
    data_files=[
        # 패키지 검색용 표시 파일과 ROS 2 명세 파일을 설치 공간에 복사한다.
        (f"{index}/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        # ros2 interface list/show가 설치된 규격을 찾는 인덱스와 원본 파일이다.
        (f"{index}/rosidl_interfaces", [f"resource/rosidl_interfaces/{package_name}"]),
        *[(f"share/{package_name}/{Path(spec).parent}", [spec]) for spec in interfaces],
    ],
    # ROS 메시지와 통신에 필요한 의존성은 패키지 명세 파일에 선언한다.
    install_requires=["setuptools"],
    maintainer="Lee",
    maintainer_email="lee@todo.todo",
    description="터틀봇 데이터, CCTV 영상, AMR 상태 구독과 AMR 명령 발행을 제공한다.",
    license="TODO: License declaration",
    entry_points={
        "console_scripts": [
            "cam_sub = vanguard_interface.cam_sub:main",
            "amr_sub = vanguard_interface.amr_sub:main",
            "amr_pub = vanguard_interface.amr_pub:main",
        ],
    },
)
