# Alpine edge build environment for the cskyv1 (C-SKY ABIv1, CK610) port
FROM alpine:edge
RUN apk add --no-cache alpine-sdk sudo bash coreutils findutils util-linux xz zstd lzip \
 && adduser -D -u 1000 builder && addgroup builder abuild \
 && echo 'builder ALL=(ALL) NOPASSWD: ALL' > /etc/sudoers.d/builder
# abuild: the cskyv1 architecture (csky-alpine-linux-musl)
RUN f=/usr/share/abuild/functions.sh \
 && sed -i 's/^\tx86_64)\t\techo "x86_64-alpine-linux-musl" ;;$/&\n\tcskyv1)\t\techo "csky-alpine-linux-musl" ;;/' $f \
 && sed -i 's/^\tx86_64-\*)\techo "x86_64" ;;$/&\n\tcsky-*)\techo "cskyv1" ;;/' $f \
 && grep -q 'cskyv1)' $f && grep -q 'csky-\*)' $f
USER builder
WORKDIR /home/builder
