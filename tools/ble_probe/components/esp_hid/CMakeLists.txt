# Подмена компонента esp_hid из ESP-IDF ради ОДНОГО исправленного файла.
#
# ESP-IDF разрешает перекрыть свой компонент, положив каталог с тем же именем
# в components/ проекта. Обычно так вендорят компонент целиком — здесь это
# 360 КБ чужого кода, который пришлось бы тащить в репозиторий и поддерживать.
#
# Поэтому вендорим ровно один файл, nimble_hidh.c, а остальные берём по пути
# из самой IDF. Diff к оригиналу — три строки, см. пометку «ПРАВКА ПРОЕКТА»
# внутри файла.
#
# Плата за это: при обновлении ESP-IDF файл надо перенести заново. Вариант
# «вендорить всё» имел бы ровно ту же проблему, только на пятнадцати файлах.
#
# Bluedroid-исходники здесь не перечислены сознательно: разведка собирается
# только с NimBLE, а тянуть ветку, которая всё равно не компилируется,
# незачем. Если когда-нибудь понадобится Bluedroid — подмену проще снять,
# чем достраивать.

# На Windows IDF_PATH приходит с обратными слэшами (C:\esp\...), а CMake
# трактует их как экранирование и падает с «Syntax error in cmake code».
# TO_CMAKE_PATH переводит в прямые слэши.
file(TO_CMAKE_PATH "$ENV{IDF_PATH}" idf_root)
set(idf_esp_hid "${idf_root}/components/esp_hid")

set(srcs "${idf_esp_hid}/src/esp_hidd.c"
         "${idf_esp_hid}/src/esp_hidh.c"
         "${idf_esp_hid}/src/esp_hid_common.c")

if(CONFIG_BT_ENABLED AND CONFIG_BT_NIMBLE_ENABLED)
    list(APPEND srcs
         "${idf_esp_hid}/src/nimble_hidd.c"
         "nimble_hidh.c")            # <-- наша правленая копия
endif()

idf_component_register(SRCS "${srcs}"
                       INCLUDE_DIRS "${idf_esp_hid}/include"
                       PRIV_INCLUDE_DIRS "${idf_esp_hid}/private"
                       REQUIRES esp_event bt)

target_compile_options(${COMPONENT_LIB} PRIVATE "-Wno-format")
