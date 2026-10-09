/* https://github.com/tmick0/generic_median */

#pragma once

#include <vector>

template <typename T>
class MedianFilter
{
public:
  MedianFilter(int windowSize = 1) { resize(windowSize); }

  /* resize(windowSize): sets the filter's window size, discarding any samples
   * gathered so far.
   */
  void resize(int windowSize)
  {
    m_size = windowSize;
    m_buf.assign(m_size, T{});
    m_tmp.assign(m_size, T{});
    m_idx = 0;
    m_cnt = 0;
    m_med = T{};
  }

  /* addSample(s): adds the sample S to the window and computes the median
   * if enough samples have been gathered
   */
  void addSample(T s)
  {
    m_buf[m_idx] = s;
    m_idx = (m_idx + 1) % m_size;

    if(m_cnt == m_size)
    {
      p_calcMedian();
    }
    else
    {
      m_cnt++;
      addSample(s);
    }
  }

  /* getMedian(): returns the median computed when the last sample was
   * added. Does not return anything meaningful if not enough samples
   * have been gathered.
   */
  T getMedian()
  {
    return m_med;
  }

private:
  int m_size = 1;
  int m_idx, m_cnt;
  std::vector<T> m_buf, m_tmp;
  T m_med;

  void p_calcMedian()
  {
    for(int i = 0; i < m_size; i++) { m_tmp[i] = m_buf[i]; }
    m_med = p_select(0, m_size - 1, m_size / 2);
  }

  int p_partition(int l, int r, int p)
  {
    T tmp;
    T pv = m_tmp[p];
    m_tmp[p] = m_tmp[r];
    m_tmp[r] = pv;
    int s = l;
    for(int i = l; i < r; i++)
    {
      if(m_tmp[i] < pv)
      {
        tmp = m_tmp[s];
        m_tmp[s] = m_tmp[i];
        m_tmp[i] = tmp;
        s++;
      }
    }
    tmp = m_tmp[s];
    m_tmp[s] = m_tmp[r];
    m_tmp[r] = tmp;
    return s;
  }

  T p_select(int l, int r, int k)
  {
    if(l == r) { return m_tmp[l]; }
    int p = (l + r) / 2;
    p = p_partition(l, r, p);
    if(p == k) { return m_tmp[k]; }
    else if(k < p) { return p_select(l, p - 1, k); }
    else { return p_select(p + 1, r, k); }
  }
};
