#include "../BMW_Lin08RawCapture.h"
#include <cassert>
int main(){
  BmwLin08RawQueue q;
  assert(q.peek()==nullptr);
  for(unsigned i=0;i<8;i++){
    assert(q.wanted(3,i));q.reserve().header=i;q.commit(3,i);
  }
  assert(!q.wanted(3,8));assert(q.dropped[3]==1);
  for(unsigned i=0;i<8;i++){assert(q.peek()->header==i);assert(q.peek()->seq==i+1);q.pop();}
  assert(!q.peek());
  for(unsigned i=8;i<30;i++){assert(q.wanted(3,i));q.commit(3,i);q.pop();}
  assert(!q.wanted(3,50));assert(q.saved[3]==30);
  assert(q.wanted(0,100));q.commit(0,100);q.pop();
  assert(!q.wanted(0,599));assert(q.wanted(0,600));q.commit(0,600);q.pop();
  assert(q.wanted(1,600));q.commit(1,600);q.pop();
  assert(q.wanted(2,600));q.commit(2,600);q.pop();
  assert(q.seen[3]==32 && q.saved[0]==2);
}
