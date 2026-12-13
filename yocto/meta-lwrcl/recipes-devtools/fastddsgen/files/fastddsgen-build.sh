#!/bin/sh
# Build fastddsgen.jar with javac alone. Fast-DDS-Gen's Gradle build fetches
# its dependencies at build time; here they come from SRC_URI instead, and the
# result is the same jar (same generated code) as `gradle assemble`.
#
# usage: fastddsgen-build.sh <Fast-DDS-Gen source> <dependency jar dir> <output dir> <version>
set -eu
S="$1"; J="$2"; O="$3"; V="$4"
CP="$J/antlr4-complete.jar:$J/rhino.jar:$J/rhino-engine.jar"
P="$S/thirdparty/idl-parser"

rm -rf "$O"
mkdir -p "$O/gen/com/eprosima/idl/parser/grammar" "$O/classes" "$O/deps"

# idl-parser: ANTLR grammar -> Java (Gradle antlr plugin equivalent)
java -cp "$CP" org.antlr.v4.Tool -long-messages \
    -package com.eprosima.idl.parser.grammar \
    -o "$O/gen/com/eprosima/idl/parser/grammar" -Xexact-output-dir \
    "$P/src/main/antlr/com/eprosima/idl/parser/grammar/IDL.g4"

find "$P/src/main/java" "$O/gen" "$S/src/main/java" -name '*.java' > "$O/sources.txt"
javac -nowarn -encoding UTF-8 --release 11 -cp "$CP" -d "$O/classes" @"$O/sources.txt"

# Resources: idl-parser templates, fastddsgen .stg templates, version file
(cd "$P/src/main/resources" && find . -type f -exec install -D -m 0644 {} "$O/classes/{}" \;)
(cd "$S/src/main/java" && find . -name '*.stg' -exec install -D -m 0644 {} "$O/classes/{}" \;)
printf 'version=%s\n' "$V" > "$O/classes/version"

# A self-contained jar, as Gradle's runtimeClasspath merge makes it.
# Keep META-INF/services: rhino-engine registers the "rhino" javax.script
# engine there, which fastddsgen uses to evaluate constant expressions.
(cd "$O/deps" && for j in "$J"/*.jar; do jar xf "$j"; done && \
    rm -f META-INF/MANIFEST.MF META-INF/*.SF META-INF/*.RSA META-INF/*.DSA META-INF/INDEX.LIST)
(cd "$O/deps" && find . -type f | while read -r f; do
    [ -e "$O/classes/$f" ] || install -D -m 0644 "$f" "$O/classes/$f"
done)
printf 'Main-Class: com.eprosima.fastdds.fastddsgen\n' > "$O/manifest"
jar cfm "$O/fastddsgen.jar" "$O/manifest" -C "$O/classes" .
