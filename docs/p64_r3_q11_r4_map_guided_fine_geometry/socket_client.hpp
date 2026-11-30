#include <sys/socket.h>
#include <sys/un.h>
#include <poll.h>
#include <unistd.h>

bool ask_r3(const std::string& address,const fs::path& event,const fs::path& source,
            const std::string& arm,double seconds) {
  if(seconds<=0 || address.size()>=sizeof(sockaddr_un{}.sun_path))return false;
  const int fd=::socket(AF_UNIX,SOCK_STREAM,0);
  if(fd<0)return false;
  sockaddr_un sockaddr{};sockaddr.sun_family=AF_UNIX;
  std::copy(address.begin(),address.end(),sockaddr.sun_path);
  const auto msg=event.string()+"\t"+source.string()+"\t"+arm+"\n";
  bool ok=false;
  if(::connect(fd,reinterpret_cast<struct sockaddr*>(&sockaddr),sizeof(sockaddr))==0 &&
     ::send(fd,msg.data(),msg.size(),MSG_NOSIGNAL)==ssize_t(msg.size())) {
    pollfd waiter{fd,POLLIN,0};
    char result=0;
    ok=::poll(&waiter,1,int(1000*seconds))>0 && ::recv(fd,&result,1,0)==1 && result=='1';
  }
  ::close(fd);
  return ok;
}
