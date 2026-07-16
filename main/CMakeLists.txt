# Application sources live under ../src (project root src/)
set(APP_SRCS
    "../src/app.cpp"
    # 新增源文件在这里追加，例如：
    # "../src/motor/foc.cpp"
)

idf_component_register(
    SRCS "main.cpp" ${APP_SRCS}
    INCLUDE_DIRS "." "../src"
    PRIV_REQUIRES spi_flash
)
