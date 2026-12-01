#include <stddef.h>
void *memcpy(void *d,const void *s,size_t n){unsigned char *p=d;const unsigned char *q=s;while(n--) *p++=*q++;return d;}
void *memset(void *d,int c,size_t n){unsigned char *p=d;while(n--) *p++=(unsigned char)c;return d;}
size_t strlen(const char *s){const char *p=s;while(*p) p++;return (size_t)(p-s);}
int memcmp(const void *a,const void *b,size_t n){const unsigned char *p=a,*q=b;while(n--){if(*p!=*q)return (int)*p-(int)*q;p++;q++;}return 0;}
void __aeabi_memcpy(void *d,const void *s,size_t n){memcpy(d,s,n);}
void __aeabi_memcpy4(void *d,const void *s,size_t n){memcpy(d,s,n);}
void __aeabi_memcpy8(void *d,const void *s,size_t n){memcpy(d,s,n);}
void __aeabi_memset(void *d,size_t n,int c){memset(d,c,n);}
void __aeabi_memclr(void *d,size_t n){memset(d,0,n);}
void __aeabi_memclr4(void *d,size_t n){memset(d,0,n);}
void __aeabi_memclr8(void *d,size_t n){memset(d,0,n);}
extern void (*__preinit_array_start[])(void),(*__preinit_array_end[])(void),(*__init_array_start[])(void),(*__init_array_end[])(void);
void __libc_init_array(void){for(void (**p)(void)=__preinit_array_start;p<__preinit_array_end;p++)(*p)();for(void (**p)(void)=__init_array_start;p<__init_array_end;p++)(*p)();}
/* Unsigned long division, without a division instruction or runtime dependency. */
unsigned long long diag_udivmod(unsigned long long n,unsigned long long d,unsigned long long *rem){
 unsigned long long q=0,r=0;
 if(!d){*rem=n;return 0;}
 for(unsigned i=0;i<64;i++){
  unsigned carry=(unsigned)(r>>63);
  r=(r<<1)|(n>>63); n<<=1; q<<=1;
  if(carry||r>=d){r-=d;q|=1;}
 }
 *rem=r;return q;
}
