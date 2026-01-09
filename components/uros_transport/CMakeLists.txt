#创建一个组件
idf_component_register(
    #组件的源文件
    SRCS "uros_transport.c"
    #组件包含的头文件，组件对外暴露了什么
    INCLUDE_DIRS "include"
    #组件依赖的组件授权，授权之后才可以跨组件include
    #而内部的源文件和头文件(include/)是默认添加的
    # #include就是在include/路径集合下找头文件，而组件内部头文件本身就在/include文件路径下
    REQUIRES micro_ros_espidf_component
)
